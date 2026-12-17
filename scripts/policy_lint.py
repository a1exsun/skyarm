"""Executable policy from docs/architecture/0001-parcel-cell.md section 10, plus first-party dependency isolation.

B1  policy-role modules (gateway, skill point picking, decoding) do not read simulator truth.
B2  no module writes object state, overwrites the integrator state or welds.
B8  a paused, non-continuous or invalid batch reports no throughput (data check on batch directories).
D1  no first-party code imports or puts on sys.path anything under research/ (third-party clones).
D2  first-party imports stay inside one environment (root MVP vs sim/perception/telemetry vs stdlib-only tools);
    policy-role modules import only policy-role modules and no simulator package.
    Nothing outside evaluation/ imports evaluation/.
D3  every third-party import is declared by the importing file's environment.

Exemptions are one line each, on the reported line: `# policy: allow B2 init -- <reason>` inside an init or reset
function of a plant-role file, or `# policy: allow B1|B2 audit -- <reason>` in an audit-role file. A malformed,
misplaced or unused exemption is itself an error. What these static rules cannot see is listed in docs/checks.md.

Usage: python3 -I scripts/policy_lint.py FILE...      static rules on .py and MJCF .xml files (repo-relative paths)
       python3 -I scripts/policy_lint.py --batch DIR...  B8 on recorded batch directories
"""

import ast
import io
import json
import posixpath
import re
import sys
import tokenize
import tomllib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
WRITES = {"qpos", "qvel", "xfrc_applied", "qfrc_applied", "eq_active", "mocap_pos", "mocap_quat"}
TRUTH = WRITES | {"xpos", "xquat", "xmat", "geom_xpos", "geom_xmat", "contact"}
STATE_SETTERS = {"mj_setState"}  # overwrite the integrator state wholesale: a teleport unless it is init or replay
INPLACE = {"fill", "put", "itemset", "setfield", "__setitem__"}
INIT_FUNC = re.compile(r"_*(init|initial|initialize|reset)(_\w*)?")
# First match wins. Anything unlisted is "policy", the strictest role, until it is classified here. A file is
# listed by exact path only after its code was read; directory grants exist only for sim/ telemetry/ and tools.
ROLES = [
    ("cockpit/protocol.py", "policy"),  # pinned: the browser-facing gateway never sees truth
    ("cockpit/server.py", "policy"),
    ("cockpit/baseline.py", "policy"),  # scripted operator: same inputs as Skydive
    ("perception/decoder.py", "policy"),
    ("perception/router.py", "policy"),
    ("perception/labels.py", "plant"),
    ("perception/scene.py", "plant"),
    ("perception/bench.py", "audit"),  # grader process: generates truth and scores reads
    ("perception/sweep.py", "audit"),
    ("perception/station_check.py", "audit"),  # grader: expected px and tilt from the station model
    ("perception/test_perception.py", "audit"),
    ("cockpit/station.py", "plant"),  # read: the one cockpit module that constructs and steps the Sim
    ("evaluation/dataset.py", "audit"),  # read: offline sample generator, writes grader-only truth
    ("evaluation/grade.py", "audit"),  # read: separate grading process over a finished batch
    ("evaluation/faults.py", "plant"),  # read: in-process fault hook, writes only sim.leak_extra and sim.supply
    ("sim/", "plant"),
    ("telemetry/", "audit"),
    ("scripts/", "audit"),
    ("research/", "audit"),
]
# Root MVP: discrete simulation without a physics engine. Any other root-level file is policy.
ROOT_MVP = {"benchmark.py", "demo.py", "expected.py", "probe.py", "qwen_policy.py", "station.py", "vision.py"}
ROOT_MVP |= {"test_benchmark.py", "test_station.py"}
POLICY_THIRD_PARTY = {"numpy", "zxingcpp", "PIL"}  # pixels in, codes out; no simulator handle
SIM_ENV = ("sim", "perception", "telemetry", "cockpit", "evaluation")  # all run with sim/.venv
# Exact-path environments inside render/: Blender's bundled Python, and one MuJoCo reference renderer.
BLENDER = {"bpy", "mathutils", "bpy_extras", "numpy"}
FILE_ENVS = {f"render/{n}": ("blender", BLENDER) for n in ("bundle.py", "scene.py", "calib.py", "test_render.py")}
FILE_ENVS["render/mjref.py"] = ("sim", {"mujoco", "numpy", "PIL", "zxingcpp"})
OFFLINE_ONLY = ("evaluation/", "render/")  # nothing outside these may import them: results must not feed back
PACKAGES = {*SIM_ENV, "render", "scripts", "research"}
IMPORT_NAME = {"zxing-cpp": "zxingcpp", "pillow": "PIL", "mlx-vlm": "mlx_vlm"}
PRAGMA = re.compile(r"#\s*policy:(.*)")
PRAGMA_FULL = re.compile(r"\s*allow\s+(B1|B2)\s+(init|audit)\s+--\s+\S.*")
B2_WORD = re.compile("weld", re.I)  # policy: allow B2 audit -- the checker's own search pattern
THROUGHPUT = re.compile(r"throughput|takt|tact|parcels?_per_(hour|min|s)|节拍", re.I)


def role(path):
    path = posixpath.normpath(path)  # "sim/../cockpit/x.py" must not borrow sim/'s role
    if path in ROOT_MVP:
        return "plant"
    return next(
        (r for prefix, r in ROLES if path == prefix or path.startswith(prefix) and prefix.endswith("/")), "policy"
    )


def _requirements(path, seen=()):
    names = set()
    for line in (ROOT / path).read_text().splitlines():
        line = line.split("#")[0].strip()
        if line.startswith("-r"):
            names |= _requirements(line[2:].strip(), seen)
        elif line:
            names.add(re.split(r"[=<>!~\[; ]", line)[0])
    return names


def _declared(names):
    return {IMPORT_NAME.get(n.lower(), n.lower().replace("-", "_")) for n in names}


def env_of(path):
    if path in FILE_ENVS:
        return FILE_ENVS[path]
    top = path.split("/")[0] if "/" in path else ""
    if top in SIM_ENV:
        deps = tomllib.loads((ROOT / "sim/pyproject.toml").read_text())["project"]["dependencies"]
        return "sim", _declared(re.split(r"[=<>!~\[; ]", d)[0] for d in deps)
    if top in ("scripts", "research"):
        return "tools", set()  # python3 -I, stdlib only
    if top == "":
        return "root", _declared(_requirements("requirements.txt") | _requirements("requirements-mlx.txt"))
    return "unknown:" + top, set()


def _docstrings(tree):
    out = set()
    for n in ast.walk(tree):
        body = getattr(n, "body", None)
        if (
            isinstance(body, list)
            and body
            and isinstance(body[0], ast.Expr)
            and isinstance(body[0].value, ast.Constant)
        ):
            out.add(id(body[0].value))
    return out


def _attr(node):
    return node.attr if isinstance(node, ast.Attribute) else None


def _write_base(node, aliases):
    """Name of the WRITES field a target expression lands in, through subscripts and one-step local aliases."""
    while isinstance(node, (ast.Subscript, ast.Starred)):
        node = node.value
    if _attr(node) in WRITES:
        return node.attr
    if isinstance(node, ast.Name) and node.id in aliases:
        return aliases[node.id]
    return None


class Visitor(ast.NodeVisitor):
    def __init__(self, path, tree):
        self.path, self.role, self.hits, self.funcs, self.docs = path, role(path), [], [], _docstrings(tree)
        self.aliases = [{}]
        self.env, self.deps = env_of(path)
        self.dir = Path(path).parent

    def hit(self, node, rule, msg):
        self.hits.append((node.lineno, rule, msg, self.funcs[-1] if self.funcs else None))

    def visit_FunctionDef(self, node):
        self.funcs.append(node.name)
        self.aliases.append({})
        # Pre-scan bindings so an alias is known wherever it is used in this scope.
        for n in ast.walk(node):
            if isinstance(n, ast.Assign) and isinstance(n.value, (ast.Attribute, ast.Subscript)):
                base = _write_base(n.value, {})
                for t in n.targets:
                    if base and isinstance(t, ast.Name):
                        self.aliases[-1][t.id] = base
        self.generic_visit(node)
        self.aliases.pop()
        self.funcs.pop()

    visit_AsyncFunctionDef = visit_FunctionDef

    def visit_Module(self, node):
        for n in node.body:
            if isinstance(n, ast.Assign) and isinstance(n.value, (ast.Attribute, ast.Subscript)):
                base = _write_base(n.value, {})
                for t in n.targets:
                    if base and isinstance(t, ast.Name):
                        self.aliases[0][t.id] = base
        self.generic_visit(node)

    def _aliases(self):
        merged = {}
        for scope in self.aliases:
            merged.update(scope)
        return merged

    def _targets(self, node, targets):
        aliases = self._aliases()
        for t in targets:
            for e in t.elts if isinstance(t, (ast.Tuple, ast.List)) else [t]:
                base = None if isinstance(e, ast.Name) else _write_base(e, aliases)  # rebinding a name writes nothing
                if base:
                    self.hit(node, "B2", f"write to {base}")
        self.generic_visit(node)

    def visit_Assign(self, node):
        self._targets(node, node.targets)

    def visit_AugAssign(self, node):
        aliased = isinstance(node.target, ast.Name) and node.target.id in self._aliases()
        if aliased:
            self.hit(node, "B2", f"write to {self._aliases()[node.target.id]}")
            self.generic_visit(node)
        else:
            self._targets(node, [node.target])

    def visit_AnnAssign(self, node):
        self._targets(node, [node.target])

    def visit_Call(self, node):
        f = node.func
        name = f.attr if isinstance(f, ast.Attribute) else f.id if isinstance(f, ast.Name) else None
        aliases = self._aliases()
        if name in STATE_SETTERS:
            self.hit(node, "B2", f"{name} overwrites the simulation state")
        if name == "copyto" and node.args and _write_base(node.args[0], aliases):
            self.hit(node, "B2", f"np.copyto into {_write_base(node.args[0], aliases)}")
        if name in INPLACE and isinstance(f, ast.Attribute) and _write_base(f.value, aliases):
            self.hit(node, "B2", f".{name}() on {_write_base(f.value, aliases)}")
        if name in ("setattr", "getattr", "attrgetter"):
            for a in node.args:
                if isinstance(a, ast.Constant) and isinstance(a.value, str):
                    if name == "setattr" and a.value in WRITES:
                        self.hit(node, "B2", f"setattr {a.value}")
                    elif name != "setattr" and a.value in TRUTH and self.role == "policy":
                        self.hit(node, "B1", f"{name} {a.value}")
        if name in ("insert", "append") and _attr(f.value) == "path":
            for a in ast.walk(node):
                if isinstance(a, ast.Constant) and isinstance(a.value, str):
                    top = a.value.strip("/").split("/")[-1]
                    if "research" in a.value:
                        self.hit(node, "D1", "sys.path points into research/")
                    elif top in PACKAGES and self._foreign(top + "/"):
                        self.hit(node, "D2", f"sys.path points into {top}/, outside the {self.env} environment")
        if name in ("import_module", "__import__"):
            arg = node.args[0] if node.args else None
            if isinstance(arg, ast.Constant) and isinstance(arg.value, str):
                self._module(node, arg.value)
            else:
                self.hit(node, "D2", f"{name} with a computed name cannot be checked")
        self.generic_visit(node)

    def visit_Attribute(self, node):
        if self.role == "policy" and node.attr in TRUTH and isinstance(node.ctx, ast.Load):
            self.hit(node, "B1", f"reads {node.attr}")
        if B2_WORD.search(node.attr):
            self.hit(node, "B2", f"{B2_WORD.pattern} ({node.attr})")
        self.generic_visit(node)

    def visit_Name(self, node):
        if B2_WORD.search(node.id):
            self.hit(node, "B2", f"{B2_WORD.pattern} ({node.id})")

    def visit_Constant(self, node):
        if isinstance(node.value, str) and id(node) not in self.docs and B2_WORD.search(node.value):
            self.hit(node, "B2", f"{B2_WORD.pattern} in a string")

    # Dependency isolation -------------------------------------------------------------------------------------
    def _module(self, node, dotted):
        parts = dotted.split(".")
        top = parts[0]
        if top == "research" or "clones" in parts:
            if not self.path.startswith("research/"):
                self.hit(node, "D1", f"imports {dotted}")
            return
        sibling = (ROOT / self.dir / (top + ".py")).exists() or (ROOT / self.dir / top / "__init__.py").exists()
        if self.dir != Path(".") and sibling:
            target = (self.dir / (top + ".py")).as_posix()
        elif top in PACKAGES:
            target = "/".join(parts[:2]) + ".py" if len(parts) > 1 else top + "/"
        elif (ROOT / (top + ".py")).exists():
            target = top + ".py"
        elif found := [d for d in (*SIM_ENV, "render") if (ROOT / d / (top + ".py")).exists()]:
            target = f"{found[0]}/{top}.py"  # another directory put on sys.path
        elif top in sys.stdlib_module_names or top == "__future__":
            return
        else:
            if top not in self.deps:
                self.hit(node, "D3", f"{top} is not declared for the {self.env} environment")
            elif self.role == "policy" and top not in POLICY_THIRD_PARTY:
                self.hit(node, "D2", f"policy-role module imports {top}")
            return
        if env_of(target)[0] != self.env:
            self.hit(node, "D2", f"{dotted} belongs to the {env_of(target)[0]} environment, not {self.env}")
        elif any(target.startswith(d) and not self.path.startswith(d) for d in OFFLINE_ONLY):
            self.hit(node, "D2", f"only {target.split('/')[0]}/ may import {target}: offline output must not feed back")
        elif self.role == "policy" and role(target) != "policy":
            self.hit(node, "D2", f"policy-role module imports {role(target)}-role {target}")

    def _foreign(self, prefix):
        """A directory this file may not put on sys.path: another environment or an offline-only tree."""
        if prefix in OFFLINE_ONLY:
            return not self.path.startswith(prefix)
        return env_of(prefix + "x.py")[0] != self.env

    def visit_Import(self, node):
        for a in node.names:
            self._module(node, a.name)

    def visit_ImportFrom(self, node):
        if node.level:
            return  # relative imports stay inside one package
        if node.module in PACKAGES:
            for a in node.names:
                self._module(node, f"{node.module}.{a.name}")
        else:
            self._module(node, node.module)


def _pragmas(src):
    out = {}
    for tok in tokenize.generate_tokens(io.StringIO(src).readline):
        if tok.type == tokenize.COMMENT and (m := PRAGMA.match(tok.string)):
            out[tok.start[0]] = PRAGMA_FULL.fullmatch(m.group(1))
    return out


def check_source(path, src):
    """Return sorted (line, rule, message) violations for one repo-relative file."""
    path = posixpath.normpath(path)
    if path.endswith(".xml"):
        return [
            (i, "B2", "MJCF " + B2_WORD.pattern)
            for i, line in enumerate(src.splitlines(), 1)
            if re.search(r"<\s*" + B2_WORD.pattern, line)
        ]
    tree = ast.parse(src, path)
    v = Visitor(path, tree)
    v.visit(tree)
    pragmas, used, out = _pragmas(src), set(), set()
    for line, rule, msg, func in v.hits:
        p = pragmas.get(line)
        if p and p.group(1) == rule:
            kind = p.group(2)
            if kind == "init" and not (rule == "B2" and v.role == "plant" and func and INIT_FUNC.fullmatch(func)):
                out.add((line, "EX", "init exemption only covers B2 inside an init/reset function of a plant file"))
            elif kind == "audit" and v.role != "audit":
                out.add((line, "EX", f"audit exemption only applies to audit-role files, this is {v.role}"))
            else:
                used.add(line)
                continue
        out.add((line, rule, msg))
    for line, p in pragmas.items():
        if p is None:
            out.add((line, "EX", "malformed exemption, expected `# policy: allow B1|B2 init|audit -- reason`"))
        elif line not in used and not any(o[0] == line and o[1] == "EX" for o in out):
            out.add((line, "EX", f"unused exemption for {p.group(1)}"))
    return sorted(out)


def batch_errors(batch):
    """B8: throughput may only appear for a continuous, never-paused, valid batch."""
    batch = Path(batch)
    manifest = json.loads((batch / "manifest.json").read_text())
    events = [json.loads(line) for line in (batch / "events.jsonl").read_text().splitlines() if line.strip()]
    reasons = []
    if manifest.get("clock") != "continuous":
        reasons.append(f"manifest clock {manifest.get('clock')!r}")
    if manifest.get("valid") is False:
        reasons.append("batch marked invalid")
    for e in events:
        if e.get("paused") is not False or e.get("clock") != "continuous":
            reasons.append(f"event seq {e.get('seq')} paused={e.get('paused')!r} clock={e.get('clock')!r}")
            break
    if not reasons:
        return []

    def keys(x, where):
        if isinstance(x, dict):
            for k, val in x.items():
                if THROUGHPUT.search(str(k)) and val is not None:
                    yield f"{where}:{k}"
                yield from keys(val, where)
        elif isinstance(x, list):
            for val in x:
                yield from keys(val, where)

    found = []
    for f in sorted(batch.rglob("*")):
        if f.suffix == ".json" and f.name != "manifest.json":
            found += keys(json.loads(f.read_text()), f.name)
        elif f.suffix == ".md" and THROUGHPUT.search(f.read_text()):
            found.append(f.name)
    return [f"B8 {batch}: throughput reported ({', '.join(found)}) but {'; '.join(reasons)}"] if found else []


def main(argv):
    if argv[:1] == ["--batch"]:
        errors = [e for d in argv[1:] for e in batch_errors(d)]
    else:
        errors = [
            f"{p}:{line}: {rule} {msg}"
            for p in argv
            for line, rule, msg in check_source(p, (ROOT / p).read_text(encoding="utf-8"))
        ]
    print("\n".join(errors) or f"policy: {len(argv)} inputs clean", file=sys.stderr if errors else sys.stdout)
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
