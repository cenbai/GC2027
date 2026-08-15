# AGENTS.md

## temp目录约定
- 项目缓存目录：`temp/`（即 `E:\Project\GC2027\temp`，已在 .gitignore 中排除，不纳入 git）。
- 所有项目相关的临时脚本、测试文件、调试截图一律放 `temp/`，不要放系统用户目录（如 `C:\Users\...\temp`）。
- 需要随仓库交付的正式工具放对应功能目录（如 `firmware/maixcam-streaming/tools/`）。

## Project purpose
- This workspace documents a 2027 engineering competition entry: an autonomous intelligent material-handling robot for the “智能搬运赛项”.
- The repo is currently documentation-first; no buildable source tree or package-manager/project files were found.

## Important files
- `docs/01-方案总览与系统架构.md`: overall task flow, hardware split, architecture, key design decisions.
- `docs/02-硬件系统设计.md`: mechanical/electrical hardware details.
- `docs/03-软件系统设计.md`: state machines, dual-controller (MaixCAM+ESP32) data flow, positioning/path planning, protocol expectations.
- `docs/04-开发计划与任务分工.md`: roadmap and team/task planning.
- `docs/技术方案.md`, `docs/赛道图.md`, and `智能搬运赛项比赛命题.md`: competition/solution reference material.

## Architecture facts to preserve
- Main compute split: MaixCAM Pro handles top-level decision/state machine, QR/task parsing, waypoint table, localization fusion, display, and laptop communication. (Luck Fox was removed from the design; its former roles were merged into MaixCAM.)
- There are two MaixCAM Pro boards: chassis MaixCAM #1 is the decision core with the chassis camera (QR scanning, waypoint table, calibration fusion); arm-end MaixCAM #2 is the end-effector/top-down vision module for color recognition, material/ring detection, placement and stacking validation.
- ESP32 S3 owns motion execution: chassis PID/odometry, SCARA + Z-axis + gripper control, IMU fusion, sensors, and local pick/place substates.
- The chassis MaixCAM communicates with ESP32 over USB CDC at 115200 baud (the debug-bridge link); UART1 is kept as a backup link. The arm-end MaixCAM reports vision results (color/ring/material deviations) to the chassis MaixCAM over UART/WiFi.
- Map maintenance (coordinate frame, position estimation, calibration reseeding) lives entirely in the ESP32 map module (`map.cpp`); MaixCAM issues target poses and calibration values only and never holds position state.
- Core task state includes `pits[0..2]` for onboard material storage and `temp_placed_color[1..3]` for matching second-batch stacking to first-batch colors.

## Editing guidance
- Keep documentation in Chinese unless adding tool-facing metadata like this file.
- Preserve competition constraints and measurements exactly: robot max size 300×300×400mm, field 2400×2400mm, cross lane width 400mm, material dimensions/weights as documented.
- Before changing software behavior or protocols, read `docs/03-软件系统设计.md`; before changing mechanical/electrical assumptions, read `docs/02-硬件系统设计.md`.
- There are no discovered build, lint, typecheck, or test commands yet. If code is added later, update this file with the exact focused commands.

## Repository notes
- `README.md` is currently empty.
- `git status` may fail with a Windows safe-directory warning because the repo is owned by `BUILTIN/Administrators`; do not assume the working tree is clean unless that is resolved.
