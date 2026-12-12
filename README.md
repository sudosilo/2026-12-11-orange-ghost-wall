Ghost Wall

Ghost Wall is a build it yourself motion sensing project for people who tinker with ESP32 boards. It needs no cameras, though one can join in.

You scatter a handful of small screen boards around a room. They talk to each other over Wi-Fi and notice when someone moves between them. A camera teacher board can vouch for an empty room and flag when something is not a person. A web page flashes the right firmware onto each board over USB and shows a live monitor.

Live at sudosilo.github.io/2026-12-11-orange-ghost-wall/

Latest change. 2026-12-11, v2026.12.11. Created Ghost Wall, a motion sensing net built from ESP32-C6 boards with small screens that feel people moving through a room using Wi-Fi alone. Added a camera teacher node on an ESP32-S3 camera board that vouches for an empty room and flags when something is not a person. One web flasher now detects which board is plugged in and installs the right firmware, a full description page explains the project, and a wall can grow to 24 boards with paced radio traffic.

See CHANGELOG.md for the full history.
