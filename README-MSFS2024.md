# Sky Dolly 0.20 – MSFS 2024 Community Edition (unofficial) – 0.20.0-ce2

An **unofficial, modified build** of [Sky Dolly](https://github.com/till213/SkyDolly), the free flight recorder and replay tool by **Oliver Knoll (till213)**, updated for Microsoft Flight Simulator 2024. It still works with MSFS 2020.

This is **not** the official Sky Dolly release and is not supported by the original author. Please report problems with this build to its maintainer (Newton N. Lumor), not to the Sky Dolly project.

---

## What changed (before → now)

### MSFS 2024 support

| Area | Before (v0.18, Oct 2024) | Now |
|---|---|---|
| SimConnect | Built against the MSFS 2020 SDK; MSFS 2024 support was never stated | Built against the **MSFS 2024 SimConnect SDK**, and ships with the 2024 `SimConnect.dll` |
| Pause handling | Reacted to every pause notification. MSFS 2024 sends these often (active pause, menus, camera changes, loading), so replays flipped between **pause and play** and stuttered | Only a **full sim pause** (ESC menu / pause key) is followed. Duplicate notifications and echoes of Sky Dolly's own pause commands are ignored |
| Following the sim pause | Always on, no way to turn it off | New option: **"Pause replay and recording when MSFS is paused"** (on by default) |

### Version 0.20.0-ce2 fixes

| Area | Before (ce1) | Now (ce2) |
|---|---|---|
| Replay stopping mid-way | A single failed update to MSFS stopped the whole replay | Replay keeps going; it only stops if MSFS stays unreachable for about 3 seconds |
| Play right after recording | Auto-record could start a new recording after the replay stopped or the aircraft was moved | Auto-record needs 10 s of idle time, resets on every replay, seek and flight load, ignores teleports and needs at least 3 m of real movement |
| Formation aircraft taxiing | Formation aircraft floated above the ground and hopped every few seconds | On the ground they rest on their own landing gear (option **"Keep formation aircraft on their own wheels while on the ground"**, on by default) |

### Touchdown and ground replay (fixed)

| Area | Before | Now |
|---|---|---|
| Altitude on the ground | Sky Dolly v0.20 (upstream) added an automatic "ground height correction". It added up a new correction every frame and **never reset it**, so in MSFS 2024 the aircraft could **sink into the runway at touchdown** and drift oddly just before it | **Off by default:** the recorded altitude is replayed exactly as recorded, the same as v0.18 |
| If you turn the correction on | Unlimited, undamped and carried over between replays | One gentle step per frame, **capped at ±30 ft**, fades out once airborne, and resets on every replay start, seek and stop |

### Smoother replay

| Area | Before | Now |
|---|---|---|
| Frame updates | When several sim frames were queued, the full aircraft state (position, engines, controls, lights…) was re-sent **once per queued frame**, all with the same stale timestamp. This flooded SimConnect and caused visible jitter | Queued frames are **combined into one update** that uses a **fresh timestamp**. The result is fewer messages and smoother motion |

### Memory (RAM)

| Area | Before | Now |
|---|---|---|
| Size of each recorded sample | Each sample carried a hidden 8-byte pointer | Pointer removed, so samples are **~10–20% smaller** (attitude, engine, controls, lights…) |
| After recording | Data storage grew by doubling and kept the extra, so it could use up to **2× the RAM it needed** | Unused space is released when recording stops |
| Loading a flight from the logbook | Same over-allocation (up to 2×) | Trimmed to the exact size after loading |
| Closing a flight / starting a new one | Old data was cleared but its **memory was kept** | Memory is actually released |
| After a replay ends | Nothing was handed back; the RAM stayed with Sky Dolly | Freed memory is **handed back to Windows** (heap compaction plus working-set trim), so MSFS can use it |
| Database cache | SQLite's cache stayed full after loading a flight | Cache is released after each flight load |

Memory is never trimmed during a recording or replay, so this can't cause a stutter.

### New feature: auto-record on gate departure

| Before | Now |
|---|---|
| You had to press **Record** yourself before pushback | Optional: recording **starts automatically** as soon as the parked aircraft starts moving (pushback, GSX pushback, or taxi out) |
| Sky Dolly connected to MSFS only after the first button press | When auto-record is on, Sky Dolly **connects at startup** and keeps retrying in the background until MSFS is running |

How it decides:
1. The aircraft must be **on the ground and stationary (< 0.5 kt) for about 5 seconds**. This "arms" the trigger.
2. Once armed, recording starts when the **ground speed goes above 1 kt** or a **pushback is active**.
3. It never triggers in the air, during a replay, or while already recording.
4. After you park at the next gate, it re-arms automatically for the next leg.

---

## Install

1. Close Sky Dolly.
2. **Back up** your current folder: copy `C:\Program Files\SkyDolly` somewhere safe.
3. Extract the zip. Open the **`SkyDolly`** folder next to this README, copy **everything inside it** into `C:\Program Files\SkyDolly` and choose **Replace the files** (Windows asks for admin permission).
4. Start Sky Dolly. Your **logbook and settings are kept**, because they're stored elsewhere.

**To roll back:** delete the folder and put your backup copy back.

---

## How to use

### Record a flight manually
1. Start MSFS and load into your flight.
2. Start Sky Dolly and press **Record** (red button, or `R`).
3. Fly. Press **Record** again (or **Stop**, `Esc`) to finish. The flight is saved to the **Logbook** automatically.

### Record automatically from the gate
1. In Sky Dolly open **File → Settings…** and choose the **Flight Simulator** tab.
2. Tick **"Automatically start recording when the aircraft leaves the gate"** and click OK.
3. Load into MSFS at a gate or parking spot and set up your aircraft as usual.
4. Start your pushback (MSFS or GSX) or taxi out. Recording starts by itself, and MSFS shows a "Recording started" notice.
5. Stop recording whenever you like (for example after parking). It re-arms for your next departure.

### Replay a flight
1. In the **Logbook** module, double-click a flight to load it.
2. Press **Play** (or `Space`). The aircraft is placed at the start position and the replay begins.
3. Drag the timeline slider to seek, and use the speed menu for slow-motion or fast-forward.
4. **Pause** in Sky Dolly (`P`) or in MSFS (ESC menu / pause key). Both stay in sync unless you turn off the pause-follow option.
5. When the replay ends or you press **Stop** (`Esc`), Sky Dolly hands its replay memory back to Windows.

### Tips for MSFS 2024
- If a replay still gets interrupted by pauses, open **File → Settings… → Flight Simulator** and untick **"Pause replay and recording when MSFS is paused"**.
- If the time of day **jumps back** during a replay, open **File → Settings… → Replay** and set **Time synchronisation** to **None**. Otherwise Sky Dolly sets the sim time from the recording.
- If the replayed aircraft **floats above or sits in the runway**, for example because you now use different airport scenery than when you recorded, open **File → Settings… → Flight Simulator** and tick **"Correct altitude on the ground during replay"**. Leave it off otherwise.
- Cameras attached to the aircraft are the smoothest. The free **drone and flyby cameras** can still jitter in MSFS 2024 itself.
- Aircraft with complex fly-by-wire systems (for example the A320neo) can fight replayed control surfaces. That comes from the aircraft, not from Sky Dolly.

---

## Known limitations
- Formation flights (several aircraft) still spawn AI aircraft the MSFS 2020 way. In MSFS 2024 some aircraft may show the default livery.
- This is an unofficial build based on Sky Dolly v0.20 source (MIT licence, © Oliver Knoll) with the changes listed above.

---

## Credits and license

- **Sky Dolly** © 2020–2024 Oliver Knoll (till213), MIT License. Original project: [github.com/till213/SkyDolly](https://github.com/till213/SkyDolly)
- **MSFS 2024 Community Edition changes** © 2026 Newton N. Lumor, released under the same MIT License.
- The full license text is in `SkyDolly\LICENSE.txt`. Third-party components (Qt under the LGPL v3, GeographicLib, cpptrace, ordered-map, SQLite, GCC/MinGW runtime, SimConnect) are listed in `SkyDolly\THIRD-PARTY-NOTICES.txt`, with their license texts in `SkyDolly\licenses`.
- The source changes are in `Source\SkyDolly-MSFS2024.patch`, which applies to the upstream Sky Dolly source.
- Microsoft Flight Simulator is a trademark of Microsoft Corporation. This build isn't affiliated with or endorsed by Microsoft, Asobo Studio or the original Sky Dolly author.
