# SkyArm

仓库只保留两样东西：仿真环境（sim/，两台松灵 NERO 加原装夹爪的工位、传送带、相机与快递生成）和 Skydive 的操作链路（cockpit/ 操作台与 J02 面板、网关、runner/ 工位，机械臂只执行 Skydive 在面板上下达的指令）。独立判分在 evaluation/，实时 3D 网页见 sim/live_view.py，离线回放在 render/。门禁入口为 `scripts/check.sh`，说明见 [docs/checks.md](docs/checks.md)。

根目录原有的规则与本机 Qwen 驱动的离散分拣演示（demo.py、station.py、vision.py、benchmark.py、qwen_policy.py 等）已删除，见提交 2e1c1a0。其历史实测结果保留在 [RESULTS.md](RESULTS.md) 和 [results/index.html](results/index.html)。
