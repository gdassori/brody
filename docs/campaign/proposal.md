[brody](../../README.md) › The idea

# The idea

**brody is bro's body.** [bro](https://github.com/gdassori/bro) is a personal assistant that listens, speaks and sees through a 22 € Wi-Fi camera. Today that camera sits on a shelf. brody is a walking base with eight legs that carries the camera around the home, so that bro can come when it is called, turn towards who is speaking and follow a person.

The camera stays what it is in bro: the head. brody adds nothing to it and changes nothing in it. It gives it a place to sit, 5 V, and legs.

## Where the idea comes from

The idea was born in a chat with a search assistant on 2026-12-20 (summarised in [`project.md`](../../project.md)). It started from a cluster of 32 ESP32 on one board and ended as "Spider-Bro": a spider with 24 servos, one ESP32 for each servo, a custom octagonal board and bro's camera as the head, for an estimated 1,125 € (about 1,150 € in its last summary).

This plan keeps the spider and the head, and replaces the rest. What changes and why is in the [design](design.md#what-is-kept-and-what-is-dropped).

The same day, while this plan was being written, the user added one more thing: "brody deve sviluppare affetto, seguirmi" (brody must develop affection, follow me). It became goals 5 and 6 below.

## Goal

A robot that:

1. **stands up, walks, turns and sits down** on a command from the home server;
2. **carries and powers bro's camera**, without any change to the camera;
3. **stays quiet and cheap to run when it is not moving**: at rest it lies on its belly with the motors off, so that bro can listen, and it stands up only to move;
4. **obeys the voice**: "come here", "turn", "sit", "stop" said to bro become movement;
5. **follows its person**: it knows who its person is, and it follows them with the tracking that bro already does with the head;
6. **grows attached**: the more time it spends with its person, the more it shows it. It turns to look at them, it greets them when they come back, it comes and lies down near them without being asked;
7. **does not hurt itself, the home or the people in it**: it does not fall down the stairs, it does not get under anybody's feet, it stops when the network drops, it sits down before the battery is empty;
8. **adapts to the ground of a home**: a door sill, a carpet, a slope, a small step. It feels the floor with its feet and keeps its body level (added on 2026-12-21, in the user's words: "noi vogliamo addattarci al terreno", "piccoli gradini, non le scale di casa").

Each goal has a number and a check in the [design](design.md#measurable-goals).

## What "sensible" means here

- **One controller, not thirty-two.** The servos have their own control loop and share a serial bus. One microcontroller drives all of them.
- **No custom board.** Only parts that can be bought ready, plus one small hand-wired board that distributes power to the legs.
- **An emulator before hardware.** The work starts without hardware: fake servos, fake buses and a fake floor carry the real code, every run can be replayed in the browser in three flat views, and the runs of CI are kept, as in bro. The code that walks in the emulator is the code that walks on the robot, and the emulator says how much torque each joint needs before any servo is bought ([design](design.md#the-emulator)).
- **Affection is a mechanism that can be read and tested.** It is a number, the bond, that grows with the time spent together and fades slowly with absence, and a list of what the body does at each level. It is not a claim about feelings, and it is not left to the mood of an LLM ([design](design.md#the-bond)).
- **Money in steps.** One leg on the bench (about 160 €) comes before the other seven. Each step has a measured gate: if the gate fails, the plan changes before the money is spent.
- **Every number has a source or a measurement.** As in bro, what is not measured says so.

## Non-goals

- **The cluster of 32 ESP32.** It was a solution looking for a problem. If it is wanted, it is another project.
- **A custom multilayer PCB.**
- **A map of the home and autonomous navigation** ("go to the kitchen"). The first version goes where it is told and follows who it sees. A map, with a 2D scanning lidar as payload, is a later phase of its own ([decision 1.18](tasks.md#phase-1-the-users-decisions), phase 10 of the plan).
- **Stairs and outdoors.** The ground brody adapts to is that of a home: carpets, door sills, a slope, a step of two centimetres (goal 8). The stairs of the house stay out.
- **A scanner** (RF, thermal, a 3D lidar). The body has a place and a connector for a payload, and nothing more; the 2D lidar of phase 10 will use it.
- **Docking and charging by itself.** In the first version a person plugs the cable.
- **Changes to the camera's hardware or firmware.** The head is bro's business.
- **Heavy computing on the robot.** As in bro, everything heavy runs on the home server.
- **Speed.** A walking pace of about 10 cm/s is enough.

## Honest note

A base with two wheels would carry the camera better, for a tenth of the money and of the noise. Legs are chosen because a spider that walks towards you and looks at you is the point of this project, and the cost of that choice (24 servos, weight, noise, about half an hour of walking per charge) is written down and measured instead of hidden. It also sets what "follow me" can mean: brody follows for minutes, then lies down near its person and follows with the head.

See also: [The design](design.md) · [The plan](tasks.md)
