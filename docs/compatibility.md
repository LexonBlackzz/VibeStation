# VibeStation Compatibility

Compatibility notes are based on limited local testing. Unless noted otherwise,
tests use the interpreter backend.

## Status Legend

- Playable
- Mostly Playable
- Boots
- Intro/Menu
- Broken
- Untested

## Game Compatibility

| Game | Region | Status | Backend | Notes |
|---|---|---|---|---|
| Bloody Roar | Unknown | Mostly Playable | Interpreter | Mostly 60 FPS, but some visual effects can drop to around 40 FPS. |
| Crash Bandicoot | Unknown | Mostly Playable | Interpreter | Tested for a few minutes. Minor texture artifacting is present, and audio drift may still exist. |
| Ridge Racer Type 4 | Unknown | Boots | Interpreter | MDEC/FMV works, and all menus worked as of testing. Not tested long enough to rate full gameplay. |
| Gran Turismo 2 | USA | Playable | Interpreter | Everything works as far as tested. |
| Gran Turismo 2 | Europe | Playable | Interpreter | Everything works as far as tested. |
| A-Train | USA | Boots | Interpreter, recompiler | Used for CPU backend/JIT testing. The intro FMV now plays to the end and continues into the controller setup by itself. Not tested in game. |
| Barbie Super Sports | USA | Boots | Interpreter, recompiler | Loads into Inline Skating and is controllable. Not tested long enough to rate full gameplay. |
| Tekken 3 | Unknown | Mostly Playable | Interpreter | FMV may look wrong, but the rest of the game seems to work okay. |
