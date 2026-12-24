# Agent notes

These extend the global conventions.

## A library below the application

This is a library that applications are built on. Nothing in it names an application, its products, files or secrets, or links to one: not the code, comments, tests, docs or CI. Describe a feature generically ("a program", "a USB headset"). An application's behaviour and its bench history belong in its own repository.

CI's "No application names" step fails on the names in use. A PR description may still say what motivated a change.

## esp-hal first

esp-hal drives the chip. A driver the chip needs goes to esp-hal upstream, and logic shared with other boards (USB host and device stacks, SD cards, A/B updates) goes to the shared crates. This crate keeps what is specific to a board: what it wires where, and the glue that hands esp-hal's peripherals to the shared crates.

## Naming

Write "ESP32-P4" for the chip and a board's full name ("ESP32-P4-NANO", "WT99P4C5-S1"), never a bare "P4".
