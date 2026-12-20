[brody](README.md) › The story of the idea

# The story of the idea

This page has three parts. The first summarises the chat in [`idea.txt`](idea.txt) as it was, on 2026-12-20. The second says what the check of the plan corrected. The third is what the user added while the plan was being written. The chat is a chat with a search assistant, in Italian; the user's own words are quoted as written, with a gloss in parentheses.

## Part one: the chat

1. **32 ESP32 on RS485.** The user asks whether 32 ESP32 can talk on an RS485 bus without external modules. The answer is no: each board needs its own transceiver.
2. **A shared bus on one board.** The user: "preferirei il cablaggio fisico, un cluster di esp32 molto vicini fra loro, stessa board addiritura possiamo pensare" (I would prefer wiring, a cluster of ESP32 very close to each other, we can even think of the same board). The answer drops RS485 and proposes a shared open-drain UART or an SPI bus, with bandwidth figures for both.
3. **The ring.** A closed ring of point-to-point links is offered as the fastest option. The user: "bella l'idea dell'anello ma non e' fault tolerant" (nice, the ring, but it is not fault tolerant). The answer offers a double ring, a bus with protection, or a 4×8 grid.
4. **The bus with resistors.** The user: "bus con resistenza di protezione, andiamo avanti" (bus with protection resistors, let's go on). The resistors are set at 150-220 ohm on every pin.
5. **What to do with the cluster.** The user asks what the cluster can do and how much computing it has. Distributed vision is proposed, then a list of uses: sound arrays, an RF spectrum analyser, robotics. Against a PC it is a mid-range laptop of fifteen years ago. The user: "sto ancora capendo cosa farci" (I am still working out what to do with it).
6. **The spider.** The user is taken by the idea of a spider robot with 24 motors. Eight legs with three joints each, one ESP32 for each joint.
7. **The scanner spider.** The user: "uno scanner ragno" (a scanner spider). Of the 32 chips, 24 move the legs and six drive scanner sensors.
8. **Designing it with an LLM.** The user asks whether an LLM can design everything: parts list, lengths of the printed parts, the files. The answer is yes as a copilot that writes CAD code and the parts list, with the user producing the files.
9. **Costs.** The chat estimates the board at 250-300 €, and the whole spider at about 740 € (standard servos) or about 1,125 € (smart servos).
10. **The budget.** The user: "no. 1125 euro va bene. e possiamo mettere in testa al ragno una camera come github.com/gdassori/bro" (no. 1,125 euro is fine. And we can put on the spider's head a camera like github.com/gdassori/bro).
11. **bro as the head.** The camera is mounted on the front of the octagonal frame; bro handles voice and vision, the cluster handles the body.
12. **The summary.** The user: "mi hai convinto, posso costruirlo, puoi crearmi un documento di sintesi ?" (you convinced me, I can build it, can you make me a summary document?). The result is "Spider-Bro": 32 ESP32-S3 on an octagonal four-layer board, 24 Feetech STS3215 servos, bro's camera as the head, about 1,150 €, in four build phases.

## Part two: what the check corrected

The plan kept the spider, the smart servos, the camera as the head and the parts designed as code. It replaced the rest. The full table is [What is kept and what is dropped](docs/campaign/design.md#what-is-kept-and-what-is-dropped) in the design. In short:

- **One ESP32-S3 instead of 32.** Each servo already has its own position loop, and all of them share one bus.
- **No custom board.** Bought parts and one hand-wired board are enough; the board was about a quarter of the money.
- **Fuses and two buses instead of resistors.** A resistor protects a pin from burning; it does not keep a bus working when one chip is stuck low.
- **The scanner is dropped.** The body keeps a place and a connector for a payload.
- **The inertial sensor** goes on the same controller.
- **The pack is checked** against the servo's voltage and the home it lives in.

Four points are not in that table:

- **(a) The bus speed.** The chat promised SPI clocks of 10-40 MHz for 32 nodes. With 150-220 ohm series resistors and 32 inputs in parallel, the RC time constant limits the clock to a few MHz.
- **(b) Direction finding.** Finding the direction of a radio signal with separate ESP32 or CC1101 receivers does not work: they give no phase-coherent samples. The scanner was dropped anyway.
- **(c) Mass and cost.** The chat counted a smart servo at 18 to 24 €; a shop in the EU sells it at 27.78 € ([hardware](docs/hardware.md#the-servo)), so the 24 servos alone are 667 € and not 500 €. Its target mass of 2.5 to 3.5 kg holds only at the top: the plan's budget is 3.5 kg ([design](docs/campaign/design.md#the-robot-in-numbers)).
- **(d) The battery voltage.** A fully charged 3S pack is at 12.6 V, too much for the 7.4 V variant of the servo.

## Part three: what the user added

On the same day, to the session that was writing the plan: "brody deve sviluppare affetto, seguirmi" (brody must develop affection, follow me). The plan answers with [the bond](docs/campaign/design.md#the-bond): a number for each person that grows with the time spent together, a list of what the body does at each level, the limits that keep a robot that follows you from getting under your feet, and a phase of the plan to build it.

Later on the same day, with the plan in hand, the user asked for a place to work before the hardware exists: "ok, aggiungiamo un emulatore su cui lavorare, con rendering 2d in diversi piani di prospettiva e replay run da CI tipo 'bro'", then "voglio che iniziamo a lavorare anche senza hardware" and "se necessario usiamo anche 2 o piu' ESP32". The plan answers with [the emulator](docs/campaign/design.md#the-emulator): fake servos, fake buses and a fake floor under the real code, every run drawn in three flat views and replayed in the browser, as bro does with its camera. One controller stays the starting point, and a second one is added if a measurement asks for it.

See also: [The idea](docs/campaign/proposal.md) · [The design](docs/campaign/design.md) · [The plan](docs/campaign/tasks.md) · [`idea.txt`](idea.txt)
