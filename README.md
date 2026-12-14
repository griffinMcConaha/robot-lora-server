# Robot LoRa Server (RAIS backend)

Backend server for the Robotic Anti-Icing System (RAIS), a University of Akron
ECE senior design robot (team DT10) that drives a planned route and spreads
salt and brine. The server lets an operator define the work area, plans the
coverage route, pushes waypoints to the robot over LoRa, supervises the run
with fail-safes, and serves a live web dashboard and API for the mobile app.

Responsibilities:
- Input area setup (base station + boundary)
- Telemetry ingestion (via LoRa bridge / base station)
- Coverage grid updates
- Path planning
- Mission supervision + operator workflows
- Bridge health/status APIs
- WebSocket live updates
- Operations dashboard (`public/index.html`, served at `/`)

## Where this fits in the system

| Repository | Role |
| --- | --- |
| [Senior-Design-Project-DT10](https://github.com/griffinMcConaha/Senior-Design-Project-DT10) | STM32F407 robot controller (state machine, sensors, drive, navigation) |
| [sb-esp32-code-DT10](https://github.com/griffinMcConaha/sb-esp32-code-DT10) | ESP32 salt/brine dispersion controller on the robot |
| **robot-lora-server** (this repo) | Backend, path planning, mission control, dashboard |

The block diagram and the end-to-end mission flow are in the
[system overview](https://github.com/griffinMcConaha/Senior-Design-Project-DT10/blob/main/docs/SYSTEM_OVERVIEW.md).
The robot's serial message formats are in that repo's
[docs/PROTOCOLS.md](https://github.com/griffinMcConaha/Senior-Design-Project-DT10/blob/main/docs/PROTOCOLS.md).

```
 mobile app / dashboard  <--HTTP + WebSocket-->  this server  <--HTTP-->  base station ESP32  <--LoRa-->  gateway ESP32  <--UART-->  STM32
```

The base station ESP32, the gateway ESP32 and the mobile app
(`robot-app-main`) are not in these repositories.

## Architecture

| File | Responsibility |
| --- | --- |
| `src/server.js` | Express app, all HTTP routes, WebSocket server, command dispatch, telemetry ingestion, fail-safe timers, demo mode |
| `src/lora_bridge.js` | Outbound path to the base station: `POST /command`, waypoint push with ACK checks, base station discovery (mDNS + candidates) and failover, status polling |
| `src/contracts.js` | Shared vocabulary for the whole stack: robot and mission states, command tokens, fault codes, LoRa wire format, API paths, WebSocket event names |
| `src/coverage.js` | Turns the boundary polygon into a coverage grid; marks visited cells |
| `src/pathing.js` | Coverage (lawn-mower) routes and A* goal routes on the grid; reduces routes to the robot's 120-waypoint limit |
| `src/mission.js` | Mission record and validated state transitions (IDLE → CONFIGURING → RUNNING ⇄ PAUSED → COMPLETED / ABORTED) |
| `src/supervision.js` | Alerts, allowed operator actions and workflow steps derived from state |
| `src/db.js` | SQLite (better-sqlite3, WAL) tables for missions and mission events |
| `src/runtime_state.js` | Saves and restores live state (area, path, robot trail) in `runtime_state.json` across restarts |
| `src/geo.js` | Small-area lat/lon ↔ metre conversions |
| `public/index.html` | Single-page operations dashboard |
| `SYSTEM_FLOW_CONTRACT.md` | Shared connection, command-lifecycle and status vocabulary for app, server and base station |

### How commands reach the robot

Every operator command (REST, WebSocket or mission action) goes through one
dispatcher, which picks one of two transports:

1. **Direct push (LAN).** The server `POST`s a plain-text line to the base
   station's `/command` endpoint. The base station is found from
   `GATEWAY_DIRECT_URL` / `BASE_STATION_URL` (default `http://192.168.4.1`, the
   base station's own access point), `BASE_STATION_CANDIDATES`, or mDNS. The
   server also polls the base station's `/status` and `/last_lora` endpoints
   (about every 120 ms) to read the robot's latest LoRa frame and the ACKs.
2. **Remote queue (server hosted elsewhere, e.g. Render).** When the direct
   path is not healthy but the base station has recently checked in, the
   command is queued. The base station posts its status to
   `POST /api/base-station/status`, pulls queued commands from
   `GET /api/base-station/command`, and reports delivery with
   `POST /api/base-station/command-ack`. In this mode the base station must
   also forward robot telemetry with `POST /api/telemetry`; the `last_lora`
   field in its status post is only kept for diagnostics.

On the wire, commands are shortened to the tokens the STM32 expects
(`FORWARD` → `F`, `AUTO` → `A`, `RESET` → `X`, and so on), and joystick input
becomes `D:<drive>,<turn>[,S:<seq>]`.

Waypoints are pushed as `WPCLEAR`, then batches of `WPB:` lines (or single
`WP:` lines), then `WPLOAD:<n>`, checking for the robot's `ACK:` line after
each step. See the STM32 repo's `docs/PROTOCOLS.md` for the exact format.

### Telemetry

The STM32 sends compact ASCII frames (`T:` about every 650 ms outside MANUAL,
`M:` in MANUAL). The server accepts these, plus a JSON form, on
`POST /api/telemetry` and from the base station poll. Each update moves the
robot on the map, marks covered cells, and is checked by the fail-safes below.

### Fail-safes

A safety timer runs every 500 ms (`SAFETY_MONITOR_INTERVAL_MS`) while a
mission is running:

| Check | Default trigger | Default action |
| --- | --- | --- |
| Stale telemetry | no telemetry for 30 s (`SUPERVISION_TELEMETRY_STALE_MS`; `render.yaml` sets 15 s) | `ESTOP` |
| Geofence | robot more than 2 m outside the boundary (`GEOFENCE_TOLERANCE_M`) | `ESTOP` |
| GPS quality | fewer than 5 satellites or HDOP above 3.0 | `PAUSE` |

Each can be switched off or given a different action with the variables in
the configuration section. The timer also starts scheduled missions.

## Run locally

Requirements: Node.js 20 (what CI and `render.yaml` use) and npm.
`better-sqlite3` is a native module; `npm ci` downloads a prebuilt binary for
common platforms, otherwise it needs a C++ build toolchain.

```bash
npm ci          # or npm install
npm start       # node src/server.js
npm run dev     # same, restarts on file changes
npm test        # all tests (pathing + HIL)
```

Default: `http://localhost:8080` (set `PORT` to change). Open it in a browser
to get the operations dashboard.

Without a base station on the network the server still runs: commands fail or
queue, and the dashboard shows the bridge as offline. To work against a real
base station on your LAN, set `BASE_STATION_URL` (for example
`http://192.168.4.1` when your computer is on the base station's own Wi-Fi).

### Data directory

Persistent data goes in `ROBOT_LORA_DATA_DIR` (default `./data`):

- `robot_missions.db` (+ `-wal`, `-shm`): SQLite mission and event history.
  Events older than `EVENT_RETENTION_DAYS` (default 30) are pruned hourly.
- `runtime_state.json`: the current area, path and robot trail, so a restart
  does not lose the operator's setup.

Copies of these files from the team's own runs are committed under `data/`.
Delete them (or point `ROBOT_LORA_DATA_DIR` elsewhere) for a clean start.

## Deploy (Render)

This repo includes [`render.yaml`](render.yaml) for one-click setup.

### Quick steps
1. Push this repo to GitHub.
2. In Render, create a **Blueprint** from the repo.
3. Set secret env vars:
   - `APP_API_KEY` (mobile app/operator requests)
   - `BOARD_API_KEY` (base station / bridge requests)

   These have no effect until auth is re-enabled in code (see API Authentication).
4. Keep the persistent disk mounted at `/var/data`.
5. Deploy and use your Render URL as the app server endpoint.

Notes:
- Use the Render URL/domain, not a static IP.
- SQLite persistence uses `ROBOT_LORA_DATA_DIR=/var/data`.

---

## API Authentication (currently switched off in code)

**In the current code, API key auth is off.** `src/server.js` sets
`API_AUTH_ENABLED = false` and starts with empty key sets, and it does not read
`APP_API_KEY(S)` or `BOARD_API_KEY(S)` from the environment. So every HTTP
endpoint is open whatever those variables say, and `/api/health` reports
`auth.enabled: false`. The rest of this section describes how the key checks
work once they are wired back up (fill `APP_API_KEYS` / `BOARD_API_KEYS` with
`parseKeyList(process.env...)` and set `API_AUTH_ENABLED` from whether any key
is configured).

**The WebSocket has no key check.** Any client that can reach the server can
connect, receive live state and send `manual.drive` / `manual.command`
events (see WebSocket events). Keep that in mind before exposing a server
that is connected to a robot.

For key rotation / multi-key deployments, you can also set comma-separated lists:
- `APP_API_KEYS`
- `BOARD_API_KEYS`

Send the key via either:
- `x-api-key: <key>`
- `Authorization: Bearer <key>`

Role behavior:
- **App key** (`APP_API_KEY` / `APP_API_KEYS`): operator/app actions (area setup, path planning, mission/operator workflows)
- **Board key** (`BOARD_API_KEY` / `BOARD_API_KEYS`): telemetry writes (`POST /api/telemetry`) and the base-station endpoints under `/api/base-station/`
- **Both keys** may read shared state endpoints (status, mission snapshots, supervision, bridge sync) and use the test menu

Rate limits (per role and client IP, per `REQUEST_RATE_LIMIT_WINDOW_MS`, default
60 s): `POST /command` 20000 by default (`COMMAND_RATE_LIMIT_PER_WINDOW`),
telemetry and base-station status 6000 (`TELEMETRY_RATE_LIMIT_PER_WINDOW`).

---

## API overview

### Health / status

- `GET /`  
  Serves the operations dashboard (`public/index.html`).

- `GET /status`  
  Compatibility endpoint for mobile app / base-station style polling.

- `GET /api/health`  
  Readiness checks (`db`, `bridge`, `telemetry`). Returns `503` when not ready.

- `GET /api/metrics`  
  App-role endpoint for operational counters (uptime, command/telemetry counts, auth/rate-limit denials, safety action count, bridge reliability state).

### Commands (app-compatible)

- `POST /command`  
  Accepts JSON or text:

```json
{ "cmd": "forward" }
```

```text
forward
```

Also handles the STM32 LoRa protocol `CMD:` prefix (e.g. `CMD:AUTO,SALT:25,BRINE:75` is normalized to `AUTO`).

Supported commands:
`FORWARD`, `BACKWARD`, `LEFT`, `RIGHT`, `STOP`, `PAUSE`, `AUTO`, `MANUAL`, `ESTOP`, `RESET`

Responds with plain text: `OK`.

**Phase E arbitration rules:**
- `AUTO` is rejected unless waypoints are already committed to the robot.
- `WPCLEAR`, `WP:...`, `WPLOAD:...` are accepted only while the mission is `CONFIGURING` or `PAUSED`.
- `RESET` is accepted only while the mission is `PAUSED`, `ABORTED`, or `ERROR`.
- Mission state is synchronized with direct operator commands:
  - `AUTO` starts/resumes
  - `PAUSE` pauses
  - `ESTOP` aborts
  - manual/drive commands pause a running mission

### Supervision

- `GET /api/supervision/summary`  
  Single app-facing payload with:
  - mission snapshot
  - LoRa bridge status
  - latest robot position + telemetry freshness
  - coverage stats
  - actionable alerts
  - allowed operator actions
  - operator workflows + notes

### Input area / boundary

- `POST /api/input-area`

```json
{
  "baseStation": { "lat": 41.0762, "lon": -81.5139 },
  "boundary": [
    { "lat": 41.0762, "lon": -81.5142 },
    { "lat": 41.0762, "lon": -81.5136 },
    { "lat": 41.0758, "lon": -81.5136 },
    { "lat": 41.0758, "lon": -81.5142 }
  ],
  "cellSizeM": 2.0
}
```

Notes:
- `cellSizeM` supports down to `0.5` meters (recommended for 0.5m coverage passes).
- Coverage progress is updated from telemetry using `COVERAGE_MARK_RADIUS_M` (default `0.5`).

### Telemetry ingestion

- `POST /api/telemetry`

Supports both existing server payloads and LoRa firmware-style telemetry.

Existing payload:

```json
{
  "robot": { "lat": 41.0761, "lon": -81.51395, "heading": 45, "speed": 0.3 },
  "source": "lora"
}
```

LoRa firmware-style payload:

```json
{
  "state": "AUTO",
  "gps": { "lat": 41.0761, "lon": -81.51395, "fix": 1, "sat": 8, "hdop": 0.9 },
  "motor": { "m1": 35, "m2": 34 },
  "heading": { "yaw": 42.1, "pitch": 0.5 },
  "disp": { "salt": 20, "brine": 80 },
  "temp": 2.3,
  "prox": { "left": 90, "right": 102 }
}
```

Fault notification (forwarded from STM32 when a fault triggers an action):

```json
{ "fault": "IMU_TIMEOUT", "action": "ESTOP" }
```

Fault codes:
`NONE`, `IMU_TIMEOUT`, `GPS_LOSS`, `MOTOR_FEEDBACK`, `PROXIMITY_WARN`, `PROXIMITY_CRIT`, `BATTERY_COLD`, `DISPERSION_CLOG`, `GENERIC`

(The current STM32 firmware never sends fault frames; this path is kept for
tools and future firmware.)

Actions:
`PAUSE`, `ESTOP`, `LOG_ONLY`

A fault payload does **not** overwrite robot position; it publishes a `fault.received` WebSocket event instead.

Base-station passthrough:
If base station `/status` JSON is forwarded here with a `last_lora` field, the inner telemetry string is auto-unwrapped.

```json
{ "battery": 85, "state": "IDLE", "mode": "LORA", "last_lora": "{\"state\":\"AUTO\",...}" }
```

### State / coverage / planning

- `GET /api/state`
- `GET /api/bridge/sync`  
  Single pull endpoint returning mission + bridge + boundary/path + robot/fault state (suitable for both app and board polling loops).
- `GET /api/coverage`
- `POST /api/path/plan`

Coverage plan mode (default when `goal` is omitted):

```json
{
  "mode": "coverage",
  "coverageWidthM": 0.5
}
```

Goal-to-goal mode (A* route):

```json
{
  "mode": "goal",
  "goal": { "lat": 41.0759, "lon": -81.5137 }
}
```

Response waypoints include `headingDeg` on each point (except final point) for direction arrows in UI.

### Mission lifecycle

- `POST /api/mission/start`
  - Requires mission state `CONFIGURING`
  - Requires committed waypoints (server may push cached path first)
  - Sends `AUTO` then transitions to `RUNNING`

- `POST /api/mission/pause`
  - Requires mission state `RUNNING`
  - Sends `PAUSE` then transitions to `PAUSED`

- `POST /api/mission/resume`
  - Requires mission state `PAUSED`
  - Requires committed waypoints
  - Sends `AUTO` then transitions to `RUNNING`

- `POST /api/mission/abort`
  - Requires mission state `RUNNING` or `PAUSED`
  - Sends `ESTOP` then transitions to `ABORTED`

- `POST /api/mission/complete`
  - Requires mission state `RUNNING`
  - Sends `PAUSE` then transitions to `COMPLETED`

### Operator workflows + notes

- `GET /api/operator/workflows`
  - Workflows: `preflight`, `recovery`, `shutdown`
  - Steps are either `derived` (from server state) or `manual` (operator acknowledges)

- `POST /api/operator/workflows/:workflowId/steps/:stepId`

```json
{
  "checked": true,
  "actor": "field-op",
  "note": "Radio check completed"
}
```

- `GET /api/operator/notes`
- `POST /api/operator/notes`

```json
{
  "text": "Obstacle removed from lane 2",
  "category": "recovery",
  "actor": "field-op"
}
```

Notes are appended to the active mission record as mission notes.

### More endpoints

Roles: **app** = app key, **board** = board key, **both** = either key.

| Method and path | Role | Purpose |
| --- | --- | --- |
| `GET /api/commands/recent` | both | Recent commands with their delivery status |
| `GET /api/mission/current` | both | Current mission record |
| `GET /api/mission/history` | both | Past missions |
| `GET /api/mission/:id/events` | both | Event log for one mission |
| `GET /api/mission/schedule` | both | The armed automatic run, if any |
| `POST /api/mission/schedule` | app | Arm an automatic run: `{ "at": <unix s or ms>, "label": "..." }`. Needs a built route and mission state CONFIGURING or PAUSED; at least 15 s in the future |
| `POST /api/mission/schedule/cancel` | app | Cancel the armed run |
| `GET /api/lora/status` | both | LoRa bridge and base station status |
| `POST /api/lora/push-waypoints` | app | Push a waypoint list to the robot: `{ "points": [...] }` |
| `GET /api/demo-mode` | both | Demo mode state, settings and readiness |
| `POST /api/demo-mode` | app | `{ "enabled": true }` turns demo mode on or off |
| `POST /api/demo-mode/spot` | app | `{ "kind": "start" \| "end" }` marks Spot A or B at the robot's current GPS position |
| `POST /api/demo-mode/path` | app | Builds a short demo route between the two spots |
| `POST /api/demo-mode/run` | app | Pushes the demo route and starts it |
| `GET /api/test-menu` | both | Diagnostics snapshot and the list of test actions |
| `POST /api/test-menu/run` | both | `{ "actionId": "..." }` runs one read-only diagnostic (bridge status, GPS readiness, telemetry snapshot, WebSocket test, state snapshot) |
| `GET /api/ws-test`, `POST /api/ws-test` | both | WebSocket diagnostics; POST broadcasts a `ws.test` event |

Base-station endpoints (board key), used in the remote-queue mode described
under Architecture:

| Method and path | Purpose |
| --- | --- |
| `POST /api/base-station/status` | Base station reports its link state, queue depth and last command status |
| `GET /api/base-station/command` | Base station takes the next queued command: `{ pending, commandId, cmd, ... }` |
| `POST /api/base-station/command-ack` | `{ "commandId": "...", "status": "forwarded" \| "acknowledged" \| "applied" \| "failed" ... }`. Aliases: `/command/ack`, `/ack`, `/commandAck`, `/cmd-ack` under the same prefix |

---

## WebSocket events

WebSocket is exposed at the same host/port. Every message is JSON:
`{ "event": "<name>", "payload": {...}, "at": <ms> }`.

Server → client events:
- `state.snapshot` (sent on connect, and after major changes)
- `area.updated`
- `telemetry.updated`
- `path.updated`
- `command.received`
- `fault.received` — `{ fault: string, action: string, at: number }`
- `mission.updated`
- `supervision.updated`
- `operator.updated`
- `ws.test` (from `POST /api/ws-test`)

Client → server events (used by the app's joystick):
- `manual.drive` with `{ drive, turn, seq? }` (percent, −100..100). The latest
  value is sent to the robot every 30 ms (`MANUAL_DRIVE_WS_FLUSH_MS`) as
  `D:<drive>,<turn>[,S:<seq>]`.
- `manual.command` with `{ command, wireCommand? }`, for example
  `{ "command": "STOP" }`. If `wireCommand` is given it is sent to the robot
  as-is (upper-cased).

These client events are not authenticated (see API Authentication).

---

## Integration model (app + board)

- App loop:
  - Write: `/api/input-area`, `/api/path/plan`, mission/operator endpoints
  - Read: `/api/supervision/summary`, `/api/state`, `/api/bridge/sync`, WebSocket events

- Board/bridge loop:
  - Write: `/api/telemetry`
  - Read: `/api/bridge/sync` (or `/api/lora/status` + `/api/mission/current`)

Both clients can operate independently if they target the same base URL and send the appropriate API key.

---

## HIL tests

Run the hardware-in-the-loop validation suite:

```bash
npm run test:hil
```

The harness runs the server against a local mock base station and validates fail-safe scenarios such as:
- stale telemetry while mission is `RUNNING`
- operator manual override pausing a mission
- ESTOP fault notifications aborting a mission
- operator workflow acknowledgements + note capture

---

## Production runbook (P0–P2)

### Environment + key setup

Required (once auth is re-enabled in code; see API Authentication):
- `APP_API_KEY` or `APP_API_KEYS`
- `BOARD_API_KEY` or `BOARD_API_KEYS`

Recommended safety/reliability:
- `TELEMETRY_FAILSAFE_ENABLED=1`
- `TELEMETRY_FAILSAFE_ACTION=ESTOP`
- `GEOFENCE_FAILSAFE_ENABLED=1`
- `GEOFENCE_FAILSAFE_ACTION=ESTOP`
- `LORA_TRANSIENT_RETRY_MAX=2`
- `BRIDGE_DEGRADED_FAILURE_THRESHOLD=3`
- `REQUEST_RATE_LIMIT_WINDOW_MS=60000`
- `COMMAND_RATE_LIMIT_PER_WINDOW=120`
- `TELEMETRY_RATE_LIMIT_PER_WINDOW=600`
- `EVENT_RETENTION_DAYS=14`
- `EVENT_RETENTION_PRUNE_INTERVAL_MS=3600000`

Mobile app (`robot-app-main`):
- `EXPO_PUBLIC_APP_API_KEY=<active app key>`

### Pre-release checks

From `robot-lora-server`:
- `node --check src/server.js`
- `node --check src/lora_bridge.js`
- `node --check src/coverage.js`
- `npm run test:hil`

From `robot-app-main`:
- `npx expo export`

Acceptance criteria:
- `/api/health` returns `200` when idle/ready and includes `db`, `bridge`, `telemetry` checks
- `/api/metrics` reachable with app credentials
- no syntax errors in changed files
- HIL tests pass

### Key rotation procedure (zero downtime)

Only meaningful once auth is re-enabled in code (see API Authentication).

1. Add new key to `APP_API_KEYS` / `BOARD_API_KEYS` while keeping old key.
2. Deploy server.
3. Update app/base-station clients to send new keys.
4. Verify traffic and auth-denied counters remain stable.
5. Remove old keys and redeploy.

### Hardware validation matrix (field gate)

Record pass/fail with timestamps:
- Telemetry stale test (during `RUNNING`)
- Geofence breach test
- LoRa link-loss test (STM32 AUTO)
- Bridge degraded test (repeat base-station TX failures)
- Operator recovery test (post fail-safe; `RESET`/resume flow)

### Backup and rollback

- Ensure persistent SQLite volume is mounted and writable.
- Snapshot DB before production deploy.
- Keep previous server image/config ready for rollback.
- On rollback, verify `/api/health`, `/api/supervision/summary`, and `/command` path.

---

## Configuration

All settings are environment variables. Defaults are in the code; the most
useful ones:

| Variable | Default | Meaning |
| --- | --- | --- |
| `PORT` | `8080` | HTTP and WebSocket port |
| `ROBOT_LORA_DATA_DIR` | `./data` | SQLite and runtime-state folder |
| `APP_API_KEY(S)`, `BOARD_API_KEY(S)` | unset | API keys; not read by the current code (auth is off), see API Authentication |
| `BASE_STATION_URL` | `http://192.168.4.1` | Base station for the direct path |
| `GATEWAY_DIRECT_URL` (alias `MANUAL_GATEWAY_URL`) | unset | Preferred direct base station URL |
| `BASE_STATION_CANDIDATES` | unset | Comma-separated extra base station URLs to try |
| `BASE_STATION_MDNS_ENABLED` | `1` | Look for the base station with mDNS |
| `BASE_STATION_LORA_POLL_MS` | `120` | How often to read the base station's latest LoRa frame |
| `LORA_REQUEST_TIMEOUT_MS` | `1500` | HTTP timeout to the base station |
| `LORA_TRANSIENT_RETRY_MAX` | `2` | Retries on a failed base station request |
| `LORA_ACK_WAIT_TIMEOUT_MS` | `3500` | How long to wait for the robot's `ACK:` |
| `LORA_ACK_REQUIRED` | `0` | `1` treats a missing ACK as a failure |
| `LORA_WP_BATCH_SIZE` | `5` | Waypoints per `WPB:` line (max 5) |
| `LORA_WP_COORD_DECIMALS` | `5` | Decimals sent for lat/lon (max 6) |
| `BRIDGE_DEGRADED_FAILURE_THRESHOLD` | `3` | Failures before the bridge is marked degraded |
| `REMOTE_BASE_STATION_STALE_MS` | `15000` | How recent a base station check-in must be for the remote queue |
| `SAFETY_MONITOR_INTERVAL_MS` | `500` | Fail-safe check interval |
| `SUPERVISION_TELEMETRY_STALE_MS` | `30000` | Telemetry age that counts as stale |
| `TELEMETRY_FAILSAFE_ENABLED` / `_ACTION` | `1` / `ESTOP` | Stale-telemetry fail-safe |
| `GEOFENCE_FAILSAFE_ENABLED` / `_ACTION` | `1` / `ESTOP` | Geofence fail-safe |
| `GEOFENCE_TOLERANCE_M` | `2.0` | Allowed distance outside the boundary |
| `GPS_FAILSAFE_ENABLED` / `_ACTION` | `1` / `PAUSE` | GPS-quality fail-safe |
| `GPS_READY_MIN_SAT` / `GPS_READY_MAX_HDOP` | `5` / `3.0` | What counts as usable GPS |
| `COVERAGE_MARK_RADIUS_M` | `0.5` | Radius around the robot marked as covered |
| `MIN_INPUT_AREA_CELL_SIZE_M` / `MAX_..._M` | `0.5` / `8.0` | Allowed grid cell sizes |
| `MAX_INPUT_AREA_CELLS` | `60000` | Largest allowed grid |
| `MAX_TELEMETRY_JUMP_METERS` | `80` | Position jumps larger than this are rejected as GPS glitches |
| `EVENT_RETENTION_DAYS` | `30` | Mission event history to keep |
| `COMMAND_RATE_LIMIT_PER_WINDOW` / `TELEMETRY_RATE_LIMIT_PER_WINDOW` | `20000` / `6000` | Per-window request limits |
| `DEMO_*` | various | Demo-mode driving and obstacle tuning |

The full list is at the top of `src/server.js` and `src/lora_bridge.js`.

## Scripts

| Command | What it does |
| --- | --- |
| `npm test` | Runs `tests/pathing.test.js` and `tests/hil.test.js` with Node's built-in test runner |
| `npm run test:hil` | HIL suite only: starts the server against a mock base station and checks the fail-safes |
| `npm run release:gate` | Syntax checks, tests and optional live endpoint checks in one command |
| `npm run ops:phase1` | Field check of the base station HTTP bridge and the LoRa ACK loop (uses `BASE_STATION_URL`) |
| `npm run ops:key-rotation:check` | Checks API-key overlap and revocation during a key rotation |
| `npm run ops:sqlite:drill` | Backs up and restores the mission database and compares row counts |

CI (`.github/workflows/server-ci.yml`) runs `npm ci`, syntax checks and the HIL
suite on every push and pull request.

## Known limits

- The WebSocket accepts drive and command events without an API key.
- Telemetry reaches the server through the base station; there is no direct
  link to the robot. In the remote-queue mode the base station must forward
  telemetry itself.
- The robot accepts at most 120 waypoints, so longer routes are thinned
  before they are sent (`fitWaypointsToLimit` in `src/pathing.js`). Demo
  routes are capped at 48.
- One robot and one base station per server.

## Node-RED starter flow

Import [`flows/node-red-lora-starter.json`](flows/node-red-lora-starter.json).

For production, replace the `inject` node with your LoRa source node (serial/MQTT) and map incoming payload to:

```json
{
  "robot": { "lat": number, "lon": number, "heading": number, "speed": number },
  "source": "lora"
}
```

---

## Notes

- Path planning runs on a grid inside the configured boundary: lawn-mower
  coverage by default, A* for goal-to-goal routes.
- Coverage marks visited cells from robot position updates.
- Base station networking: the default direct URL `http://192.168.4.1` is the
  base station's own Wi-Fi access point. The Wi-Fi network names are set in
  the base station firmware, not here.
- LoRa telemetry rate: the STM32 sends a `T:` frame about every 650 ms outside
  MANUAL, and `M:` frames in MANUAL (on change, at least every 1.2 s).
- `/` serves the dashboard from `public/` (the static files take priority over
  the JSON endpoint list that the `GET /` route would otherwise return).
