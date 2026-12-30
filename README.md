# 双手速拧 · Two Hands

**[你来打乱，让双手解](https://8august8.github.io/cube-hands/)** · [Open in English](https://8august8.github.io/cube-hands/#lang=en)

拖一个角块，输入打乱公式，或点「随机打乱」。点喇叭打开拧动声。点「分享局面」，把同一道题交给朋友。

直接试手法　[食指＋中指连拨](https://8august8.github.io/cube-hands/#s=R%20U2%20R%27&lang=zh) · [Ua](https://8august8.github.io/cube-hands/#s=R2%20U%20R%20U%20R%27%20U%27%20R%27%20U%27%20R%27%20U%20R%27&lang=zh) · [Ub](https://8august8.github.io/cube-hands/#s=R%20U%27%20R%20U%20R%20U%20R%20U%27%20R%27%20U%27%20R2&lang=zh) · [橙底完整复原](https://8august8.github.io/cube-hands/#s=L%27%20D%20L%20F2%20U2%20L2%20F%27%20U%27%20L%20D%20L%27%20B%27%20L%27%20B%27%20U%20R2%20B%27%20R%20B%20L%27%20L%20U%27%20L%20U%20D%20U&lang=zh)

点击「让双手解」看现场求解。规划后会标出十字底色，十字、前两层、OLL 和 PLL 完成时会显示分段时间。U2 旁的手指提示跟着每一拨切换，R2 也会在经过 90° 时验色。

[![双手握住打乱的三阶魔方](cover.jpg)](https://8august8.github.io/cube-hands/)

### 它能看到什么

规划器只读 54 格颜色。分阶段 CFOP 先定十字与四对角棱，再认 OLL，最后认 PLL。竞速模式会提前比较顶层代价。双手从输入朝向握起，需要换方向时，手腕会一起转动魔方。

### 怎么计时

大字从按下按钮计到画面结束，含等待、准备和计算。仿真用时另列，从预握结束算起。在线求解的可见动作以 1× 为上限。底部的短片是实测轨迹回放。音效根据画面中的实际转角触发，默认静音。

页面在浏览器中运行 MuJoCo。手腕使用理想化六自由度平台，每毫秒更新一次 52 路驱动。魔方通过接触转动，逐拨验色并检查末尾稳定性。偶尔会滑手，未通过会直接显示。推荐使用支持 WebGL 2 的新版桌面浏览器。

### 看代码

点「一行代码与源码」下载浏览器物理与规划核心，或查看 Python 参考实现。单行 Python 用 LZMA 和 Base85 封装，体积包括解压执行部分，依赖和模型另计。Python 和浏览器的规划、控制策略与用时有所不同。

| 文件 | 字节 | 范围 |
|---|---:|---|
| `solve.py` | 11,417 | Python 求解器和公式表 |
| `control.py` | 52,267 | Python 求解和电机控制，需配套文件与模型 |
| `motor.py` | 339 | 仅控制右腕 R2 往返，需模型与初始握姿 |

### Try a scramble

Drag a tile or enter Singmaster notation. The live solver runs locally in a Web Worker. A stage-by-stage CFOP planner reads the 54 sticker colours. A separate speed mode looks ahead to the last layer. Each turn is checked from the simulated pieces. The large timer measures elapsed wall time and includes stalls. The bottom strip replays recorded trials. This is a simulation with idealized wrists. The contact controller can slip or fail a check.

Try an [index–middle double flick](https://8august8.github.io/cube-hands/#s=R%20U2%20R%27&lang=en), [Ua](https://8august8.github.io/cube-hands/#s=R2%20U%20R%20U%20R%27%20U%27%20R%27%20U%27%20R%27%20U%20R%27&lang=en) or [Ub](https://8august8.github.io/cube-hands/#s=R%20U%27%20R%20U%20R%20U%20R%20U%27%20R%27%20U%27%20R2&lang=en). Press Solve to run each case live. The bottom colour and stage splits appear as the hands work.

To run this static release locally, open a terminal in the repository, run `python -m http.server 8000 --bind 127.0.0.1` and visit the local address it prints.

### Acknowledgements

Inspired by [Heuristic Learning by Jiayi Weng](https://trinkle23897.github.io/learning-beyond-gradients/). The hand meshes and model were adapted from [WUJI Hand](https://github.com/wuji-technology/wuji-description). The puzzle is adapted from [MuJoCo Cube](https://github.com/google-deepmind/mujoco/tree/main/model/cube). Simulation uses [MuJoCo](https://github.com/google-deepmind/mujoco) and rendering uses [Three.js](https://threejs.org/). The OLL numbering follows the [PyCuber chart](https://github.com/adrianliaw/PyCuber/blob/master/pycuber/solver/cfop/oll_algos.csv). Original cube sounds were generated with Sound. See **Credits & licences** in the page for the bundled third-party notices.
