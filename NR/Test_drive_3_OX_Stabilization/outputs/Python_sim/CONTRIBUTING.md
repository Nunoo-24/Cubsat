# Contributing to Cube ADCS

## 1. Introduction

This document defines the development and collaboration guidelines for the Cube ADCS project, developed by a team of five students from the Master's in Aerospace Engineering at the University of Aveiro.

The objective is to maintain an organized, traceable, and collaborative development process.

## 2. Repository Structure

The project is divided into four main directories:

- `Cube_Firmware/` — Embedded software for the ESP32-S3.
- `Ground_Station/ground_station/` — Ground station application and telemetry.
- `Simulator/` — Dynamic models, simulations, and validation.
- `Docs/` — Technical documentation, interfaces, and reports.

## 3. Branching Strategy

The `main` branch contains the integrated version of the project.

All development must be performed in separate branches created from an updated `main`.

Recommended naming conventions:

- `feature/description` — New functionalities.
- `fix/description` — Bug fixes.
- `Docs/description` — Documentation updates.
- `setup/description` — Development environment and configuration.

Examples:

`feature/imu-acquisition`

`feature/motor-control`

`feature/ground-station`

Branches should represent specific tasks rather than permanent assignments to individual team members.

## 4. Commit Messages

Commits must contain short, descriptive messages.

Recommended prefixes:

- `feat:` — New functionality.
- `fix:` — Bug correction.
- `docs:` — Documentation changes.
- `chore:` — Maintenance and configuration.
- `test:` — Tests and validation.
- `refactor:` — Internal improvements without changing functionality.

Example:

`feat: implement IMU data acquisition`

## 5. Pull Requests

All changes to `main` should be integrated through Pull Requests.

Before requesting a merge:

1. Verify that the changes work as intended.
2. Review the modified files.
3. Provide a clear description of the changes.
4. Include relevant testing results.
5. Request a review from another team member whenever possible.

Pull Requests should remain focused on a specific task or functionality.

## 6. Development Guidelines

- Use descriptive names for variables, functions, and files.
- Document relevant engineering assumptions and decisions.
- Keep subsystem interfaces clearly defined.
- Avoid committing temporary files, generated files, or local virtual environments.
- Never commit passwords, access tokens, or other credentials.
- Test changes before integration.
- Maintain consistency with the existing project architecture.

## 7. Documentation

All significant technical decisions should be documented in the `Docs/` directory.

Documentation should include sufficient information to understand the implementation, reproduce tests, and justify engineering decisions.

The project documentation and code should use English whenever possible.

## 8. Team Collaboration

Before starting a new task, update the local `main` branch and create a new working branch.

Communicate changes that may affect shared interfaces or other subsystems.

Each team member is responsible for keeping their contributions documented, tested, and compatible with the integrated system.