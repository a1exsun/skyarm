// Inert synthetic elements only. No browser, gateway, real observation or input.
import assert from "node:assert/strict";
import { localReply } from "./web/reply.js";

for (const outlet of "ABCDQ") {
  const store = new Map();
  const storage = { getItem: (k) => store.get(k), setItem: (k, v) => store.set(k, v) };
  let row;
  const doc = {
    querySelector(selector) {
      assert.equal(selector, "main");
      return {
        before(node) {
          assert.equal(row, undefined);
          row = node;
        },
      };
    },
    createElement(tag) {
      return {
        tag,
        value: "",
        addEventListener(name, fn) {
          assert.equal(tag, "button");
          assert.equal(name, "click");
          this.click = fn;
        },
        setAttribute(name, value) {
          assert.equal(name, "aria-label");
          assert.equal(value, this.textContent);
        },
        append(...nodes) {
          this.children = nodes;
        },
        replaceChildren(...nodes) {
          this.children = nodes;
        },
      };
    },
  };
  localReply(doc, storage);
  const [label, input, button] = row.children;
  assert.equal(label.htmlFor, input.id);
  assert.equal(label.textContent, "本地答复内容");
  assert.equal(button.textContent, "确认本地答复");
  assert.equal(input.value, "");
  assert.equal(input.maxLength, 21);
  const synthetic = `ab1234ef SA23456789 ${outlet}`;
  for (const bad of [
    "",
    synthetic.toUpperCase(),
    `${synthetic}\n`,
    `${synthetic} `,
    synthetic.replace("SA", "sa"),
    synthetic.replace(" ", "  "),
    `${synthetic.slice(0, -1)}E`,
    "<img src=x>",
  ]) {
    input.value = bad;
    button.click();
    assert.equal(store.size, 0);
    assert.equal(row.children[1], input);
  }
  input.value = synthetic;
  button.click();
  assert.equal(input.value, "");
  assert.deepEqual([...store.values()], ["1"]);
  assert.equal(row.children.length, 1);
  assert.equal(row.children[0].tag, "h2");
  assert.equal(row.children[0].textContent, `本地答复 ${synthetic}`);
  input.value = synthetic.replace("ab", "00");
  button.click();
  assert.equal(row.children[0].textContent, `本地答复 ${synthetic}`);
  localReply(doc, storage);
}
