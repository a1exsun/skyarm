# k04 单一变量复测预登记

等待明确交接和定向门禁，当前只做静态检查。保留 [k02 失败](FEED_PAIR_RESULTS.md) 和 [k03 载荷对照](FEED_STRIP_RESULTS.md)。以 c3f6051、4b7cc52、70ebee0、e0c0be5 为基准，按 3b54e04 分离固定承台。唯一物理变化是将各固定面、反射板和 entry、slot、full 一起原位放到所属无关节子体，仍为静态固定支撑。移动面、坡度、缝宽、传感范围、五层光幕、每步触区、原厂双臂及两指、整面上游、唯一限力横轴、相机、方件来料和时步保持原样。禁止删读数、按目标屏蔽、变更阈值或原件。

- 一次建场，同一时钟 C 后 B。k02 的 1.60 m 初始中心距、f01 00 位姿、两次曝光间隔、抓放、退臂、输送、错道拒绝与上游预送均原样。预约 B 时 C 的实物必须仍在固定 C 首区。验收沿用 [k02 登记](FEED_PAIR.md) 全部门槛。不把局部排空视作固定末端卸货。
- 对照首个固定承重步与原步 36871，复核原步 36880 拒绝点的五层载荷与光幕。报告共同前缀位置、速度和控制差异。另列首件卸清、固定 C 存量、B 预送、空架换位、第二次到件和 B 跨缝进度。任何故障均保留最后求解步及积分后终态，按 final.qvel 给出两件实际线速和横轴速度，区分实发带速与物件运动。不在中止后追加制动或假定停车。
- 预留 512 MiB、100000 步，按 1000 步分块，报告与原始量同 k02。建议 90–150 s，Mac 本机单进程、nice 19，OPENBLAS_NUM_THREADS、OMP_NUM_THREADS、VECLIB_MAXIMUM_THREADS 均设 1。未来获准时仅一次 `nice -n 19 sim/.venv/bin/python -B -c 'from sim.feed_isolated_trial import run; run()'`，新目录 sim/out/feed_pair/k04，评分 sim.feed_isolated_score.score()，禁止覆盖、重试或追加选参。
