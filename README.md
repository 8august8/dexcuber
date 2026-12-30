# DexCuber

You scramble a Rubik’s Cube. Two simulated dexterous hands solve it in your browser.

**[Try it live](https://8august8.github.io/dexcuber/)**　·　[Watch a full solve in 33.074 s](https://8august8.github.io/dexcuber/solve.mp4)　·　[Try that scramble](https://8august8.github.io/dexcuber/#s=F%20D%27%20F%27%20R2%20U%27%20R2%20B2%20L2%20U%27%20F%27%20L2%20B%27%20U%20B2%20R2%20F2%20D%27%20R2%20B2%20L2&lang=en)　·　[中文](https://8august8.github.io/dexcuber/#lang=zh)　·　[Offline download](https://github.com/8august8/dexcuber/releases/latest)

[![DexCuber repeats the four-move trigger six times with two simulated hands. Click to watch the full solve.](preview.gif)](https://8august8.github.io/dexcuber/solve.mp4)

*This loop shows six repetitions of `R U R′ U′` in 4.781 simulated seconds. The [full video](https://8august8.github.io/dexcuber/solve.mp4) follows one scramble from the first grip to the stability check.*

## Give the hands a scramble

Drag a sticker, paste a scramble, or hit **Shuffle**. Press **Solve**. The hands pick a bottom colour, rotate the whole cube when needed and work through Cross, F2L, OLL and PLL. Turn on sound for the clicks. **Share scramble** copies a link that anyone can try.

Try a [two-finger U2](https://8august8.github.io/dexcuber/#s=R%20U2%20R%27&lang=en), [Ua](https://8august8.github.io/dexcuber/#s=R2%20U%20R%20U%20R%27%20U%27%20R%27%20U%27%20R%27%20U%20R%27&lang=en) or [Ub](https://8august8.github.io/dexcuber/#s=R%20U%27%20R%20U%20R%20U%20R%20U%27%20R%27%20U%27%20R2&lang=en). The default **Staged CFOP** mode commits to each stage in turn. **Lookahead** considers the last layer earlier and can skip stages.

## How a finger trick becomes code

I started cubing in fifth grade. Last year I used two ALOHA grippers for a three-edge cycle. Now, in my first year as a PhD student, I wanted to see if a pair of five-fingered hands could do a whole solve.

For a U2, I told a coding agent how my index finger starts the turn and my middle finger finishes it. The other thumb and three supporting fingers keep the lower layers still. The agent wrote a controller, ran it in MuJoCo, inspected missed turns and contact forces, then revised the code. This loop is inspired by [Jiayi Weng’s Heuristic Learning](https://trinkle23897.github.io/learning-beyond-gradients/). Open **HL & Code** to scrub through the two fingers’ measured contact forces millisecond by millisecond.

- The [planner](src/search.js) reads 54 sticker colours. The [scheduler](src/anchor.js) connects turns, finger tricks and regrips.
- The [controller](src/servo.js) updates 52 actuator targets at 1 kHz. After setup, only hand and wrist motion drives the cube through contact.
- The [observer](src/observe.js) reads the simulated pieces after each quarter turn. The [audit](src/audit.js) checks the stickers, alignment, contact, limits and final stability. If the hands slip, you see the failure.

## Timing and reliability

The full video re-renders one browser run on its recorded clock, at 1× throughout. **33.074 s** elapsed from the click to the last frame, including planning, pre-grip and stalls. The simulation took **31.451 s** after pre-grip, including a 200 ms hold. All 65 quarter turns passed. Your wall time depends on your device.

On a [held-out set of 160 scrambles](trials.csv), the Staged CFOP physics worker passed **158/160** on the first attempt. It solved 79 of 80 browser-style shuffles and 79 of 80 uniformly sampled legal states. The two failures missed a turn. Successful runs had a median simulation time of 39.72 s and a maximum of 46.34 s. These tests ran the physics worker without drawing the scene.

This is a browser simulation with an adapted WUJI Hand model, idealized six-axis wrists, direct access to simulated state, and synthesized turn sounds. I don’t have a pair of physical dexterous hands yet. If you build them and would like to try this together, I’d love to hear from you.

## Run it locally

Download **DexCuber.html** from [Releases](https://github.com/8august8/dexcuber/releases/latest) and open it in a recent desktop browser with WebGL 2. Or run the following from the repository root and open the local address it prints.

```sh
python -m http.server 8000 --bind 127.0.0.1
```

<details>
<summary>Rebuild the physics worker and explore the Python versions</summary>

The site ships with the worker already built. To rebuild it from the [JavaScript sources](src), run the following in a clean checkout with Node and npm.

```sh
npm install --no-save --package-lock=false three@0.182.0 esbuild@0.27.3
npx esbuild src/worker.js --bundle --minify --target=es2020 --legal-comments=none \
  --format=esm --external:./mujoco.js --alias:solver-table=./src/planner.mjs --outfile=physics.js
```

The [Python solver](src/python) and [single-line programs](src/one-line) are separate implementations. The 339-byte example controls only an R2 and the return turn. The 11,417-byte solver and 52,267-byte controller include their unpackers. Dependencies, hand models and other required files are separate. Open **HL & Code** for the matching packages and usage instructions.

</details>

## Credits and license

[MIT](LICENSE) covers original DexCuber software. Models, dependencies and media have separate terms. See [third-party credits and modifications](THIRD_PARTY.md) and [full notices](NOTICES.txt) for WUJI Hand, MuJoCo, the MuJoCo cube, Three.js and PyCuber.
