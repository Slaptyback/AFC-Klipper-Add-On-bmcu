# Parked lane swap (Snapmaker U1)

The parked lane swap moves the slow part of a lane change off the print's
clock. On a toolchanger, a head that has several lanes behind it (a BMCU
feeding one U1 head) normally changes lane at the `T<n>` that picks the
head up again: unload the old lane, load the new one, purge. With this module
the unload starts right after the old lane's last line and the long filament
moves run while another head prints.

It is optional and printer specific: Snapmaker U1 only. Without an
`[AFC_parked_swap]` section nothing is loaded and `T<n>` behaves as before.

Supported units: the BMCU (`[AFC_BMCU]`) and the ViViD (`[AFC_vivid]`). The
ViViD's parked moves are built but have not run on hardware yet. A lane of
any other unit is refused ("has no parked swap support") and left to the
stock `T<n>`.

## How a swap runs

| Phase | When | What happens |
|---|---|---|
| Release | `CHANGE_TOOL_PARKED`, head still picked up | the tip is formed at the temperature the head already has, the filament is pulled out of the gears, the head sensor must read clear, the head is docked and the old lane is written out of it (see "AFC's state during a swap" below) |
| Background | head docked, another head prints | the old lane is pulled back (a BMCU lane to behind the merger, a ViViD lane behind its load switch), then the new lane is fed to the docked head's sensor and left waiting there |
| Finish | `CHANGE_TOOL_PARKED_FINISH`, before the swap's own `T<n>` | waits for the background work, picks the head, has the unit take hold of the waiting lane, feeds the rest of the way to the nozzle, purges |

The file keeps its ordinary `T<n>` after the finish command. After a finished
swap AFC finds the lane already loaded. After a refused or failed swap the
`T<n>` runs AFC's whole stock change, so the stock change is the fallback in
every case.

### AFC's state during a swap

At the end of either release (`tip_form: attached` or `docked`), once the
head is docked, the old lane is written out of the head: the head's
`lane_loaded` is empty and the lane's `tool_loaded` off, saved at once. Its
status stays `Tool Unloading` until its unit has it back, so a failure in
between is still reported as half done. From the release on its filament is
out of the nozzle, and AFC's stock change takes a lane its head still names
as loaded: a `T<n>` of that lane would skip both its unload and its load and
print on with the filament retracted, also after a restart, since AFC saves
and restores `lane_loaded` and `tool_loaded` but not the status. A dock that
fails leaves the lane loaded, as AFC's own unload does when it fails before
its long retract.

The cost: after a failed pull-back, the `T<n>` of the new lane no longer
unloads the old lane itself. Its load stops at the unit's own checks while
the old lane's filament is still in the path and pauses: a BMCU refuses while
the old lane's channel still holds the route to that head (BMCU-Klipper's own
rule), or while the toolhead sensor sees filament; a ViViD reads "Hub not
clear". The finish's message gives the unit's own advice for clearing the old
lane first (`parked_swap_clear_advice`), by default `LANE_MOVE` until the
toolhead sensor and the hub read clear, or `AFC_RESET` and select the lane; a
BMCU's is `LANE_UNLOAD` (eject it) or the lane's own tool change, which feeds
it from where it is.

The module never sets a nozzle temperature. It only checks that the nozzle is
at the print's own target before it moves filament through the hot end.

## Configuration

Copy `templates/AFC_Parked_Swap_U1.cfg` into your AFC config folder and
include it. All keys:

| Key | Default | Meaning |
|---|---|---|
| `enabled` | `True` | Off: the commands exist and every `CHANGE_TOOL_PARKED` is refused |
| `extruders` | required | Comma list of the heads whose lanes may swap parked. Each name is an `[AFC_extruder]` name or its `extruder_name` |
| `dock_command` | `PARK_{EXTRUDER}` | Command that docks a head. `{EXTRUDER}` is the head's Klipper extruder name in upper case |
| `dock_timeout` | `20.0` | Seconds for the park detector to read parked, 1 to 60 |
| `feed_position` | `docked` | `docked`: feed in the background into the docked head. `forward`: feed at the finish, with the head moved straight forward from its dock |
| `forward_distance` | `150.0` | mm of the forward move |
| `forward_speed`, `forward_accel` | printer `max_velocity`, `max_accel` | For the forward move |
| `gear_feed_distance` | `0.0` | mm the docked head's own extruder draws the waiting filament into its gears, see "Into the gears" below. 0 is off. Not yet run on hardware |
| `far_chunk` | `0.0` | ViViD: length of one move of a docked pull-back and of the long part of a docked feed. 0 uses the hub's `move_dis`. See "Tuning the ViViD's speed" below |
| `selector_chunk` | `5.0` | ViViD: length of one move of the selector cam while its head is docked, when the cam does not stop in the MCU. The lane's selector switch is read between moves, so the cam stops up to this far past the switch |
| `sensor_stop` | `mcu` | ViViD: how a docked move toward a switch stops. `mcu`: the switch's MCU endstop stops the motor on the trip; `chunks`: short moves with the switch read between them, as before. See "The stop in the MCU" below. Not yet run on hardware |
| `job_timeout` | `135.0` | Seconds the finish command, or a pick with no finish before it, waits for the background work before it stops it. A unit can report a longer budget of its own (`parked_swap_time_budget`) |
| `tip_form` | `attached` | `attached`: AFC's own tip step with the head still picked up. `docked`: the tip is formed on the docked head, see "The tip formed on the docked head" below. Not yet run on hardware |
| `purge_cmd` | empty | The command the finish purges with, see "The purge into the chute" below. Empty: AFC's own `poop_cmd`, as the stock `T<n>` |

`feed_position`, `forward_distance`, `forward_speed`, `forward_accel`,
`gear_feed_distance`, `far_chunk`, `tip_form`, `purge_cmd` and `sensor_stop` can be set
for one extruder by appending its name as written in `extruders`, for example
`feed_position_extruder3: forward`.

### The purge into the chute (`purge_cmd`)

The finish purges the length it is given (`PURGE_LENGTH`) after the load,
as AFC's stock load does with its `poop_cmd`. The U1 macros' `SNAPMAKER_PURGE`
reads that length too and purges it in blobs of at most 80 mm, each no longer
than the extruder's `max_extrude_only_distance` allows.

With `purge_cmd` set, the finish runs that command in the place of
`poop_cmd`: `<purge_cmd> PURGE_LENGTH=<length> EXTRUDER=<extruder>`, or without
`PURGE_LENGTH` when the finish got none, with AFC's own wipe and kick around
it in AFC's order, under AFC's own `poop`, `wipe` and `kick` settings. Empty,
the finish calls AFC's own purge exactly as before.

The template defines `AFC_PARKED_SWAP_PURGE`, which purges the length in one
move: it reads the length as AFC's own `Poop.cfg` does, `params.PURGE_LENGTH`,
60 mm when none is given and no minimum. A length over the extruder's
`max_extrude_only_distance` is refused by Klipper. It uses the U1 macros'
`MOVE_TO_DISCARD_FILAMENT_POSITION` and `SNAPMAKER_BRUSH`.

At start-up a `purge_cmd` that names no G-code command is warned about once
and that extruder purges with AFC's `poop_cmd`. The status object's
`purge_chute` map reads true for an extruder only when its `purge_cmd` is set
and found and AFC's `poop` is on, the only case in which the finish purges
the length it is given. The Rosetta engine prints only a prime band on the
tower, and passes the rest of the flush as `PURGE_LENGTH`, for the heads
whose `purge_chute` reads true, and only for a swap that gets a finish; a
swap that fails and falls back to the stock `T<n>` gets AFC's own purge (60
mm with the U1 macros) and only the prime on the tower.

## Commands

| Command | Does |
|---|---|
| `CHANGE_TOOL_PARKED LANE=<lane>` or `TOOL=<n>` | The release, the dock, then starts the background work and returns. `LANE` is the lane to load next; `TOOL=<n>` is resolved as `T<n>` is. Refused swaps are logged and raise no error |
| `CHANGE_TOOL_PARKED_FINISH LANE=<lane>` or `TOOL=<n>`, `[PURGE_LENGTH=<mm>]` | Waits for the background work and finishes the load. Does nothing when no swap was started |
| `AFC_PARKED_SWAP_STATUS [EXTRUDER=<name>]` | Reports each extruder's job, and how each of its legs toward a switch stopped |
| `AFC_PARKED_SWAP_CANCEL [EXTRUDER=<name>]` | Stops a running job safely, closes a job that is waiting for its finish |

The slicer places `CHANGE_TOOL_PARKED` right after the outgoing lane's last
path, before the tool change away from its head, and
`CHANGE_TOOL_PARKED_FINISH` just before the swap's own `T<n>`.

A refused swap is logged, raises no error, moves nothing and is left to the
stock `T<n>`. A swap is refused when:

- the module is disabled, or the printer is not a Snapmaker U1;
- `LANE` or `TOOL` is missing, or names no lane;
- the lane's extruder is not listed in `extruders`, or has no park detector;
- a parked swap is already running on that extruder or on that unit;
- AFC is in the middle of a tool change, or already holds a saved toolhead
  position;
- filament is loaded in the bypass;
- the head is not the active one;
- no lane is loaded in the head, or the lane asked for is already loaded
  there;
- the unit of either lane cannot do the parked moves, or refuses that lane
  (see the unit's section below);
- either lane uses a custom load or unload command;
- the lane asked for has not finished PREP, is not ready to load, or its hub
  is not clear.

If `[AFC_form_tip]` has a `toolchange_temp` above 0 and AFC's own tip
forming is in use (`form_tip_cmd: AFC`), AFC's tip step would set the nozzle
temperature. The module causes no heater write, so every parked swap is
refused while it is set and the stock `T<n>` does each change. The module
warns about it at start-up; set it to 0 to leave every temperature to the
print. The value is read at every swap, so `SET_TIP_FORMING` counts.

## Status

`printer["AFC_parked_swap"]` reports `enabled`, `extruders`, `tip_form` (per
extruder, where the tip is formed: `docked` only when `tip_form: docked` passed
the start-up check, else `attached`), `purge_chute` (per extruder, true when
the finish purges the length it is given, see "The purge into the chute"),
`sensor_stops` (per extruder, for each leg of its last job that moved toward a
switch, by lane and leg, for example `lane2 hub`: `mcu`, or `chunks: ` and why;
see "The stop in the MCU") and, per extruder
under `jobs`, the `phase` (`idle`, `release`, `pull_back`, `feed`, `ready`,
`finish`, `done`, `failed`, `cancelled`), the `outgoing` and `incoming` lane,
the `result`, the `error` text, the `feed_position`, `gear_fed` (mm fed
into the head's gears while docked), `tip_form` (where this swap forms its tip)
and `tip_form_time` (seconds the docked tip form and unload add to the
background work, 0 when attached). A refused swap shows
as `phase: idle` with `result: refused` and the reason in `error`. Lanes keep
AFC's ordinary lane states.

## Units

A unit can swap parked when it has the methods `parked_swap_pull_back` and
`parked_swap_feed`. `parked_swap_pre_tip`, `parked_swap_pre_tip_docked`,
`parked_swap_clear_head`, `parked_swap_engage`, `parked_swap_abort`, `parked_swap_time_budget`,
`parked_swap_gripped`, `parked_swap_refusal`, `parked_swap_feed_foreground`,
`parked_swap_gear_follower`, `parked_swap_clear_advice` and `parked_swap_holds`
are optional.
`parked_swap_clear_head(lane, extruder, gcmd=gcmd)` runs in the release after the tip is
formed, in place of the `tool_stn_unload` retract: the unit takes the filament
out of the head as its own unload does and returns `(ok, reason)`, or `None`
to leave the head to `tool_stn_unload`. The BMCU has it for a U1 head: the
BMCU stops following, and when the head's sensor still reads filament, the
extruder and the BMCU pull the strand out together, up to 120 mm in 20 mm
chunks at the same speed. A sensor still reading after that, or a pull the
filament is held against, fails the release. The head's sensor must read
clear after either way.

The BMCU pulls a lane back as its own unload rewinds it: to behind the
merger, not to the unit. The length is the hub's `afc_bowden_length` plus its
`hub_clear_move_dis`, less what the channel already moved past the head
during the release, and the lane is recorded staged there. A pull that ends
short came back to the channel's switch and the lane is recorded at the unit.
The hub's `afc_unload_bowden_length` is not used. A lane a job fed to the
head and that is pulled back again (no finish, another lane loads) is
retracted the same way.
`parked_swap_clear_advice(lane)` returns how to clear a lane a failed job left
in the path, as a clause starting in lower case with no final period; the
finish's message uses it instead of AFC's own advice.
`parked_swap_holds(lane)` returns whether the unit still holds the record of
the lane the job's feed left at the head (the BMCU: its prestage and grip
record, which `AFC_BMCU_STOP` and a restart forget). Without that record the
stock `T<n>` cannot take the lane over and stops at the head's sensor, so the
finish then loads nothing and fails with where the filament is and how to
clear it. A unit without the method is taken to hold it.

### The tip formed on the docked head (`tip_form: docked`)

Built, not yet run on hardware. With `tip_form: docked` the release does
only what needs the head picked up, and the rest of the unload runs while
another head prints:

- The release: AFC's quick pull of 2 mm, the lane's buffer off, the lane
  synced and selected, the unit's `parked_swap_pre_tip_docked` when it has
  one, then the move toward the dock. That move is the first leg of the U1's own park
  path, read at run time from the head's Klipper extruder (`xy_park_position`,
  `y_idle_position`, `extruder_grab_dir`, `horizontal_move_x`,
  `retract_x_dist`, `fast_move_speed`, the park position from
  `extruder_config.json` when the U1 keeps it there): out to the idle line
  in Y when the head is beyond it, else along X toward the dock. The tip's
  opening retract of 15 mm and AFC's Z hop ride on its first
  `15 x speed / unloading_speed_start` mm, so the retract runs at
  `unloading_speed_start`; the rest is a plain move. A shorter leg runs
  slower so the retract keeps that speed, and is logged. The leg runs at the
  head's `switch_accel`, as the park does, the print's acceleration put back
  after it. Within 1 mm of the Z maximum there is no hop, logged: the nozzle
  never goes down on its way across the print. Then the dock command, which
  makes the rest of the same park path.
- In the background, before the pull-back: the rest of AFC's tip form, from
  the live `[AFC_form_tip]` values (the retract through the cooling tube,
  the cooling moves, the skinny dip and its pauses), then `tool_stn_unload`,
  then the head's sensor must read clear, with up to
  `tool_max_unload_attempts` extra short retracts. These run on the docked
  head's own extruder without the toolhead, at the speed and acceleration
  Klipper would give AFC's own extrude only moves (the extruder's
  `max_extrude_only_velocity` and `max_extrude_only_accel`). The heater is
  read before each move and never written: below `min_extrude_temp` the job
  fails. A pause of the skinny dip starts once the move before it has ended.
- The U1's filament entangle detector of the head, when the print has it on,
  is told to skip its check while these moves run, as the U1's own feeder
  does around its loads and unloads: until a background move has run, the
  extruder's position already reads as moved, and a retract would read as
  an extrusion its feeder wheel does not see.
- The BMCU follows the extruder by itself, in the mode its docked pre-tip
  set. A unit whose lane has to be moved in step
  (`parked_swap_gear_follower`, the ViViD's drive) has the module move it in
  step with every move of the tip and of `tool_stn_unload`, as AFC syncs the
  lane for its own tip. The lane is synced for the opening retract in the
  release and unsynced before the dock. AFC switches the motor of every lane
  but the picked head's off at a pick, and the engine's next `T<n>` picks
  another head seconds after the release. The tip's steppers are held from
  the end of the release on (see "The guard against a foreign move"), so
  that switch-off is held back until the job hands them back, and the job
  forms the tip at once. A move still cut under the tip by anything else
  fails the job, as it does for any tip move.
- On a ramming toolhead (`tool_start: buffer`, the ViViD's), AFC's own buffer
  branch runs on the docked head: after the tip the drive alone takes the
  buffer back in the lane's short moves, each followed by 0.5 s, while the
  buffer does not read trailing; one more move than `tool_max_unload_attempts`
  without it fails the job, none at all when that is 0. Then
  `tool_stn_unload` with both in step, and no sensor check, as that branch
  has none. A buffer move a pick cut short is made again, up to 20 times. The
  budget counts these moves at the attempt limit.
- AFC's state: written out of the head at the end of the release, as for an
  attached swap (see "AFC's state during a swap"). After a failure in the
  tip form, a stock `T<n>` of that same lane loads it again from its unit,
  which stops at the hub or at the head's sensor while filament is still
  there; a `T<n>` of another lane of the head finds the head empty and stops
  at the same checks or at the unit's own; after a restart the saved state
  is the same.
- The time this takes is added to the finish's budget and shown as
  `tip_form_time`.
- AFC's park macro before the tip (`park: True`) is not run: the tip is
  formed in the dock.
- A head forms its tip attached instead, logged, when: AFC cuts
  (`tool_cut`), forms no tip (`form_tip: False`) or forms it with a macro of
  its own (`form_tip_cmd` other than `AFC`); there is no `[AFC_form_tip]`;
  `ramming_volume` or `toolchange_temp` is above 0; a move of the tip form
  or of the retract out of the gears has no speed (0 or below, including
  `tool_unload_speed`); the Klipper has `motion_queuing` or the head's
  extruder stepper cannot be driven; `dock_command` is not the U1's
  `PARK_<extruder>`; the U1 has no park position for the head; one of the
  moves is longer than `max_extrude_only_distance`; or a lane's unit cannot
  follow (it has only `parked_swap_pre_tip`, whose pause would hold the
  move, or neither a docked pre-tip nor a stepper to move in step; on a
  ramming toolhead, a unit that names no stepper to take the buffer back
  with, or a lane without a short move speed). This is checked at start-up,
  with one warning, and again at each release.
- The Rosetta engine leaves its own tool-change retract and wipe out before
  `CHANGE_TOOL_PARKED` for a head the status shows docked; AFC's quick pull
  stands in for that retract. When a swap falls back to attached, the
  attached release starts with the same quick pull. When a swap on such a
  head is refused, the head being left still gets the quick pull of 2 mm
  (after the temperature check, nothing else), so the stock change does not
  dock it unretracted.
- With the fork's U1 macros (`form_tip_cmd: SNAPMAKER_MOVE_THEN_UNLOAD`)
  every head forms its tip attached: set `form_tip_cmd: AFC` to use this.
- That macro is upstream AFC's unload (one tip form, then a second of fan
  and the wipe), at whatever temperature the head has:
  the parked swap sets none. A lane the print has no temperature for (one
  left in the head from an earlier print) is therefore left to the stock
  tool change, which heats to that lane's own temperature first, unless the
  head's target already is that temperature within `temp_wait_tolerance`.

### Into the gears on the docked head (`gear_feed_distance`)

Built, not yet run on hardware. With `gear_feed_distance` above 0 and
`feed_position: docked`, the background work goes one step further: after
the new lane has reached the head's sensor, the unit takes the filament up
(`parked_swap_engage`) and the docked head's own extruder turns by
`gear_feed_distance`, so the gears grip the filament. The lane is still not
loaded: AFC keeps showing the head empty, and the load to the nozzle and
the purge stay at the finish, which then moves `tool_stn` less what was fed.

- The extruder is turned without the toolhead, in four moves at 5 mm/s. A
  BMCU follows by itself; a unit that names a lane stepper to turn with the
  gears (`parked_swap_gear_follower`, the ViViD's drive) has it moved in
  step.
- A BMCU keeps a record of the grip for its own load (`parked_swap_gripped`)
  and is fed only while the lane's hub reads clear: AFC's stock load starts
  only through a clear hub, so its load can take the gripped lane over. The
  BMCU's hub is virtual and reads clear until the lane is loaded.
- A ViViD's hub is its load switches, so a fed ViViD lane holds it occupied,
  and the ViViD keeps no grip record. The module keeps the grip itself
  (`gear_fed`): whenever no finish will run for the lane (a pick with no
  finish before it, the finish asked for another lane,
  `AFC_PARKED_SWAP_CANCEL`, a failed finish), it first backs the lane out of
  the gears with the extruder and the drive in step, by the longer of the
  length in the gears and `tool_stn_unload`, plus one `short_move_dis` (the
  BMCU's own back-out), then pulls it back behind its load switch as for any
  fed ViViD lane. After a Klipper restart the grip is not remembered, as the
  BMCU's record is not: the stock `T<n>` stops at AFC's "Hub not clear";
  retract the lane out of the gears with the extruder first, then pull it
  back. A job stopped or failed after the feed also leaves the lane in the
  gears; its finish, or a later pick of the head with no finish, backs it
  out and pulls it back in the same way. After a cancelled print it is left
  there, and the log says how far it is in and how to clear it.
- On a ramming toolhead the head's sensor is the buffer's advance switch,
  which the ViViD's docked feed ends on.
- The nozzle temperature plays no part: the filament must stop short of
  the hot end. Klipper's cold extrude check does not see this move, so the
  module enforces its own limit: `gear_feed_distance` must be below the
  extruder's `tool_stn` less the cooling distance of `[AFC_form_tip]`
  (`cooling_tube_position` plus `cooling_tube_length`, 45 mm by default). A
  value over the limit is warned about at start-up and every parked swap on
  that extruder is refused until it is corrected.
- To set it, measure on the head: the distance from the head's sensor to
  the gears, and from the sensor to where the hot end begins. The value
  must reach past the gears and stay well short of the hot end. Check
  `tool_stn` (sensor to nozzle) at the same time, the limit is taken from it.
- It is skipped, with one log line, when the lane did not reach the head's
  sensor, when the head has no sensor, when the extruder's stepper cannot be
  driven, or, for a unit whose lane the module does not move, when the hub
  reads occupied or the unit keeps no grip record. The swap then ends as
  with 0: waiting at the sensor.
- With `feed_position: forward` the value is ignored, with one warning at
  start-up: the head is picked up when it is fed.


### ViViD (`[AFC_vivid]`)

Built, not yet run on hardware. The ViViD's drive and selector are Klipper
steppers, and AFC's own lane moves and homing make the toolhead wait for
them, which would stall the printing head. While the ViViD's head is docked
the module therefore moves them on a motion queue of their own. A move toward
a switch stops on it in the MCU (see "The stop in the MCU" below); with
`sensor_stop: chunks`, or where that cannot be used, it is made in short
moves with the switch read between them, and a stop is seen between two
moves, so it can overshoot by one move.

- The release is AFC's own unload of a ViViD head: the lane takes the buffer
  back to its trailing switch, then the extruder retracts `tool_stn_unload`.
- Docked, the lane is pulled back until its load switch clears (in chunks:
  in moves of `far_chunk`, the hub's `move_dis` by default), at most the
  hub's `afc_unload_bowden_length` plus `homing_overshoot`. A lane pulled a little
  too far only parks further back. If the hub still reads occupied the lane
  is pulled on, up to the hub's unload length. It then goes on by the hub's
  `hub_clear_move_dis`, where a ViViD lane parks, and its drive is switched
  off.
- The selector cam is turned to the new lane until that lane's selector
  switch closes (in chunks: in moves of `selector_chunk`), then by the lane's
  `selector_cal_distance` if one is set.
- The new lane is fed past the hub in moves of the hub's `move_dis`, then up
  the tube: all but `load_undershoot` of the hub's `afc_bowden_length` (in
  chunks: in moves of `far_chunk`), then the rest (in chunks: moves of
  `short_move_dis`) until the head's sensor (the buffer's advance switch on a
  ramming toolhead) triggers. The
  drive is then switched off, as every lane of a docked head is.
- Speeds are the lane's own long and short move speeds. Each move starts
  from rest, so the background work is slower than a stock load or unload;
  the module works out the ViViD's time budget from its lengths and speeds.
  See "Tuning the ViViD's speed" below.
- If another head's pick switches the ViViD's motor off for any part of a
  move, that move is made again, up to 20 times in one leg. A move that was
  already over when the motor went off is not repeated. A move of a set
  length with no switch to stop on is never made again: the move clear of the
  hub then parks the lane closer, a cam move fails the swap.
- Every switch-on and switch-off of the ViViD's motors is scheduled after the
  last one already on that motor's enable line and after the toolhead's own
  queued moves, so the MCU gets them in order.
- A ViViD lane fed to the head holds the hub occupied, and AFC's stock load
  pauses with "Hub not clear" in front of an occupied hub. So when no finish
  will run for a fed ViViD lane (the head picked without one, the finish
  asked for another lane, `AFC_PARKED_SWAP_CANCEL`, a finish that fails
  before the load, a job that stopped or failed after its feed), the module
  first pulls the lane back behind its load switch, where a stock load
  starts from. In a pick or a failed finish this runs before the command
  goes on; otherwise it runs in the background and a later pick of the head
  waits for it. If the pull-back fails the lane stays in the tube, and the
  stock tool change stops with AFC's hub error.
- With `feed_position: forward` only the pull-back runs docked. The feed runs
  at the finish with AFC's ordinary lane moves and homing.
- A ViViD lane is refused when its hub cuts on unload (`cut: True`), when it
  loads direct, when its head has no toolhead sensor, or on a Klipper that
  has `motion_queuing` (the moves need the U1's Klipper). A ViViD whose lanes
  feed more than one head is refused too, and warned about at start-up:
  AFC's pick of the other head syncs that head's lane and homes the ViViD's
  selector for it, under a job.
- `post_unload_macro` is not run for a lane pulled back docked.
- Two docked ViViD heads can move at the same time: each stepper has its own
  motion queue.

#### The stop in the MCU (`sensor_stop`)

With `sensor_stop: mcu`, the default, a docked move toward a switch is armed on
that switch's endstop in the MCU, as Klipper's homing arms it, without the
toolhead: the module arms AFC's own endstop of the switch, queues the leg's
whole length (the move to the hub: one hub `move_dis`) in the same step, and
the MCU stops the motor when the switch trips. The module waits with the
reactor alone. A stop request, a cancel or another head's pick switching the
motor off ends the move at the MCU's next report; after a pick the move is
armed again from where the motor stopped, up to 20 times in one leg. A move
is armed whatever the print does, paused or idle included: AFC's own homing
of a held stepper waits for the job (see "The guard against a foreign move"
below). Read from code, not yet run on hardware.

| Leg | Switch it stops on |
|---|---|
| Pull-back (`back`) | the lane's load switch clearing |
| Cam (`cam`) | the lane's selector switch |
| To the load switch (`stage`) | the lane's load switch |
| To the hub (`hub`) | the lane's own load switch, which is what makes the ViViD's virtual hub read occupied; armed one hub `move_dis` at a time, as AFC homes to the hub |
| Up the tube (`tube`, `head`) | the head's sensor: on a ramming toolhead the buffer's advance switch |
| Buffer taken back on the docked head (`buffer`) | the buffer's trailing switch, in one move as long as AFC's short moves together |

The hub's clear after the pull-back (`hub_clear`) stays with the host: the
lane's own load switch is clear by then, so a hub that still reads occupied
is held by another lane's switch. A hub with a switch of its own is stopped
on by that switch. Moves of a set length (the tip moves, `tool_stn_unload`,
the feed into the gears, the back-out, the move clear of the hub) are made
as before.

A leg stops in the MCU only when all of these hold; otherwise it is made in
chunks, and `sensor_stops` says why:

| Condition | Otherwise, in `sensor_stops` |
|---|---|
| The extruder's `sensor_stop` is `mcu` | `chunks: sensor_stop is chunks` |
| The switch has one of AFC's MCU endstops (not a polled one, such as the U1 head's own filament sensor or an FPS buffer) | `chunks: its sensor is not an MCU endstop` |
| That endstop stops this motor alone | `chunks: its endstop stops other steppers too` |
| The motor is not synced to an extruder at that moment | `chunks: <stepper> is synced to an extruder` |
| The endstop's switch does not already read where the leg stops | `chunks: its endstop's switch already reads the state the leg stops on` |

And while it moves:

| Event | What happens |
|---|---|
| The switch trips | the motor stops in the MCU; the distance to the trip and past it are logged at debug level |
| The switch never trips | the move ends at the leg's limit and the leg fails as before |
| "Communication timeout during homing", or any other error of the MCU side | the MCU has stopped the motor; nothing pauses or shuts down. The rest of that leg runs in chunks, logged, and `sensor_stops` says `chunks: ` and the error, `two MCUs, ` first when the switch is on another MCU than its motor (the load and buffer switches of the ViViD's buffer board). Klipper's own 50 ms window between two MCUs is kept |
| The MCU stopped on the switch, but the host does not read it there | the rest of that leg runs in chunks |

A move the MCU stopped early keeps its planned length on the motor's queue,
which the MCU drops; the next move of that motor starts after its planned
end, and the job hands the drive and the cam back to AFC only once that has
passed. Long legs whose switch is found early therefore still take their
planned time before the next move of the same motor: the hub is armed one
`move_dis` at a time for that reason.

The time budget counts a leg that can stop in the MCU as its armed moves,
each with one lead, and each repeat after a pick as one more such move. A
leg that falls back to chunks while the job runs adds its chunks to the
job's budget, and the finish and a waiting pick wait on the budget as it is
then.

#### The guard against a foreign move

While a job moves a Klipper stepper in the background, nothing else may move
or home it: a second homing on a stepper the MCU holds armed shuts the MCU
down ("Can't add signal that is already active"), and any foreign move that
overlaps one of the job's queued moves breaks the step queue's time order or
reaches the MCU late, which ends the print too. The module guards these
steppers itself, without changing AFC.

**What is held, and when.** From the job's first background move of a
stepper until the job's work ends and the stepper is handed back (its last
move over as planned): the ViViD's drive and selector, and the docked head's
own extruder stepper on any unit (the docked tip form, the feed into the
gears, the back-out). The docked tip's steppers are held from the end of the
release, before the next head's pick. Chunked moves are held as armed ones
are. The background pull-back of a lane no finish will run for, and one made
in a pick or a finish, are held the same way.

**Before a window opens, and before each move armed on a sensor,** the job
waits while AFC is busy with an operation on its units: a prep of one of their
lanes (AFC marks it for the whole prep, so a ViViD's prep, which homes and
moves several times, is waited for from its first move to its last), a
`HUB_LOAD`, an eject or a calibration of one, or a foreign call the module
has let through on one of their steppers, or on the job's head, and that is
still running. The wait is bounded by the job's budget; past it the job
fails, saying what it waited for. A release is refused while such an
operation is under way. AFC's G-code commands cannot run while a window opens
from G-code, and are refused while the job runs.

AFC shows a `HUB_LOAD`, an eject and a calibration by the lane's status
(`HUB Loading`, `Ejecting`, `Calibrating`) and sets it back only once its
command has ended. A command that failed leaves the status, and the unit then
reads busy: the refusal and the job's failure name the lane and its status.
`AFC_RECOVER_LANE LANE=<lane>`, taking the lane's filament out, or loading
it again clears it, as does a restart.

**What is wrapped.** For that window only, on those objects only, and put
back in a `finally` (each only while it is still the module's own):

| Method | On | Catches |
|---|---|---|
| `set_trapq` | each held MCU stepper | every way steps are made for it: AFC's lane moves and its homing drip, `FORCE_MOVE` / `STEPPER_BUZZ`, a sync to an extruder (AFC's, or `SYNC_EXTRUDER_MOTION`). It counts only when the stepper's queue changes and the call is not the module's own: the same queue again or none (an unsync) changes nothing that steps |
| `motor_enable`, `motor_disable` | each held stepper's enable line | every write of that line: `FORCE_MOVE` / `STEPPER_BUZZ` switching it on first, `M84`, `M18` and the idle timeout, `SET_STEPPER_ENABLE`. A write that changes nothing, and the module's own, pass |
| `do_homing_move` | the drive's and the selector's AFC stepper objects | every AFC homing of them (prep, `AFC_SELECT_LANE`, the pick's select, eject, `AFC_LANE_RESET`, `HUB_LOAD`, `AFC_STEPPER_HOME`), before Klipper's homing reads its start time and arms |
| `do_enable` | the same objects | AFC's own enable writes, its pick's among them |

**A foreign move or homing**, in its caller's greenlet: the job's steppers are
claimed, so the job queues, arms and switches nothing more on them; the job is
told to stop with the true cause ("a homing move of Vivid_1_selector while
the parked swap held it"); the call waits until the job has ended its armed
move (at its next poll) and the MCU's time is past every planned end and
enable change of those steppers; then the wraps are removed and the call goes
on as AFC or Klipper made it. The job then fails at its next check, and its
report at the finish (or in a pick) says where its lanes are. The wait is
bounded at 10 s past the planned ends. It stalls the caller, a print's G-code
included, for up to the rest of the job's current move. While the call waits,
the job's claimed steppers take no move of the job; once let through, and for as
long as it runs, the job's units count as busy, so no new window opens under
it.

A move still armed at the bound is never let through, since a second arm
shuts the MCU down. Only a move armed 10 s past its planned end does that,
which means its MCU no longer answers. The refusal is logged. An AFC homing
then gets AFC's own "not homed" answer, with nothing moved, which its callers
carry on with: prep logs that the lane did not reach its load switch,
`AFC_SELECT_LANE` that it failed. Any other call (a move, a sync,
`FORCE_MOVE`) gets an error: in a G-code command a G-code error, under AFC's
own moves a pause.

**AFC's own `do_enable`** on a held stepper is held back, logged at debug,
and not written: AFC's handler of every pick switches the lanes of the other
heads off, once per lane, and four ViViD lanes are four calls on one drive.
Written during a job, such a switch-off would cut the job's move, and could
reach the pin before the job's own pending switch-on, out of order. At the
hand-back the module sets the last state AFC asked for itself, after its own
last change: off, as the pick asks, unless one of its lanes is then the
active head's loaded lane, or on. It waits for that change to be on the pin
before it removes the wraps. Picks come during a job, so this stops nothing.

**Any other write of a held enable line** (`FORCE_MOVE` switching the motor
on, `M84`, `M18`, the idle timeout, `SET_STEPPER_ENABLE`) is a foreign move:
the job is told to stop, and the write goes on at once, no earlier than just
after the job's last change on that line, so it reaches the pin in order. It
is not made to wait: `M84` writes every line with one print time it reads
first, so a wait inside it would leave the other lines' writes in the past.

**AFC's lane commands** for a unit a running job holds are refused, with why
and what to do: wait for the job (`AFC_PARKED_SWAP_STATUS`) or stop it with
`AFC_PARKED_SWAP_CANCEL`, then run the command again. Left alone they would
move the job's lane, or the cam or drive under it, and strand the job's
filament:

| Command | Registered by AFC as |
|---|---|
| `LANE_MOVE`, with or without `FORCE` | mux on `LANE` (AFC refuses it while printing, but not in a pause or with `FORCE`) |
| `LANE_UNLOAD` (the eject) | mux on `LANE` |
| `HUB_LOAD` | mux on `LANE` (not registered for ViViD lanes) |
| `AFC_SELECT_LANE` | mux on `LANE`, `_AFC_SELECT_LANE` with `show_macros` |
| `AFC_UNSELECT_LANE` | mux on `UNIT`, `_AFC_UNSELECT_LANE` with `show_macros` |
| `AFC_LANE_RESET` | plain command naming `LANE` |

`AFC_RESET` is a prompt and is left alone; the `AFC_LANE_RESET` its buttons
run is refused. Commands for other units go to AFC untouched.

The refusals swap entries of Klipper's G-code registry for the time the job
runs: the job's lanes' and units' values in those mux commands' tables
(`mux_commands`), and the plain command's handler (`ready_gcode_handlers`),
exactly as Klipper's `gcode.py` keeps them. This is fragile in two ways, and
both are contained:

- It relies on how Klipper stores its registry. Both Klipper and the U1's
  Klipper keep it this way, and the test suite swaps and restores against
  Klipper's own `GCodeDispatch`. A registry without those tables is not
  swapped, so the commands then run as AFC has them.
- Another module may replace the same entry while the job runs. Each entry is
  put back only while it is still the module's own wrapper; otherwise it is
  left, and a warning is logged. The same rule holds for the wrapped methods.

**Not covered.** A change of the drive's rotation distance (the buffer,
`SET_EXTRUDER_ROTATION_DISTANCE`) spoils the job's distances without breaking
the step order. A ready job waiting for its finish holds nothing: AFC's
commands may then move its waiting lane, and the finish still loads as if the
lane were where the job left it. Klipper's toolhead calls `generate_steps`
through a method it stored at start-up, which cannot be wrapped; every step
source sets the stepper's queue first, which is wrapped. The enable line's
re-enable on the next steps is kept the same way; once a window ends, a
wrapper Klipper kept there calls the line itself.

#### Tuning the ViViD's speed (`far_chunk`, `selector_chunk`)

These apply to the moves made in chunks: `sensor_stop: chunks`, a leg that
cannot stop in the MCU or falls back to chunks, and the hub's clear.

Every move of a docked ViViD costs its own travel time plus a fixed part. A
move cannot start before the toolhead's own queued moves end: with the
printer idle that is 0.3 s away, while another head prints up to about 2 s.
After the move come 0.3 s to settle and 0.1 s for the look at the switch. So
one move costs its travel plus 0.7 s idle and up to 2.45 s while printing.
A move of length `d` at speed `v` and acceleration `a` travels for
`2 * v/a + (d - v*v/a) / v` seconds when it reaches `v`, and for
`2 * sqrt(d/a)` when it is too short to.

`far_chunk` is the length of one move of the long part of a pull-back or a
feed. Longer moves are fewer and faster. The price: a stop request, a cancel
or another head's pick switching the motor off is only acted on between two
moves, so the filament can travel up to one `far_chunk` further than wanted,
and a move repeated after a switched-off motor can overshoot by as much. On
the pull-back the lane stops up to one `far_chunk` past its load switch. The
short moves at the head (`short_move_dis`) are not affected.

`selector_chunk` does the same for the cam: at 5 mm a cam turn of 100 mm is
20 moves, about 56 s while printing.

With the ViViD template's values (2000 mm tubes, 120 mm/s, 50 mm/s^2, short
moves of 10 mm at 50 mm/s, cam 100 mm from the next lane, `selector_chunk`
5), a pull-back, a cam change and a feed that find every switch where it is
expected take about:

| `far_chunk` | One long move, idle / printing | Whole job, idle | Whole job, printing |
|---|---|---|---|
| 0 (the hub's `move_dis`, 75) | 3.1 s / 4.9 s | 198 s | 334 s |
| 300 | 5.6 s / 7.3 s | 106 s | 173 s |
| 600 | 8.1 s / 9.8 s | 93 s | 149 s |

A stock unload or load moves the same 2000 mm in one move of about 19 s.
The time budget the finish waits for is the worst case: every leg run to
its limit while printing, the cam turned once by its whole
`max_selector_movement` (the release leaves the outgoing lane selected, so
the pull-back does not turn it), and 20 repeats of the longest move for the
picks of other heads. With these values that is about 1257 s at the
default, 975 s at 300 and 969 s at 600, of which 450 s is the full cam turn
in 5 mm moves. The lead of the toolhead's print time is measured at every
move; once one larger than 2 s is seen, the budgets count that instead, and
the module logs it.

### BMCU (`[AFC_BMCU]`)

The BMCU moves the filament with its own motor over its own serial link, so
it needs no extra configuration. Its hub is virtual (`switch_pin: virtual`),
as in the template: a lane waiting at the head leaves it reading clear, so
AFC's stock load can take that lane over. Behind a hub with a real switch
the waiting lane holds the hub occupied, and the module pulls it back with
the BMCU's pull-back before the stock change, as for a ViViD.

- Before the tip is formed the BMCU gets the pull-back length of this unload
  (the retract to the merger: the hub's `afc_bowden_length` plus its
  `hub_clear_move_dis`), its encoder is read, and it starts easing its buffer.
- Docked, the channel is brought to rest and what it moved past the head
  since the tip form comes off the length; it waits for the buffer to sit
  away from its stops, pulls back to behind the merger,
  and checks that the filament is back at the channel switch and that the
  head's sensor reads clear before it marks the channel empty. The buffer
  resting on a stop is not read as a jam during this pull-back, because the
  extruder no longer holds the filament; `unload_timeout` still applies.
- The feed into a docked head runs with a gentler contact threshold (63 % of
  the buffer at most) until the head's sensor triggers. The channel is then
  left idle and still marked empty, with the filament waiting at the head.
  If the filament meets resistance before the sensor, the feed stops there
  and the finish feeds the rest once the head is picked.
- At the finish the BMCU marks the channel loaded and starts following the
  extruder, just before the filament is taken to the nozzle.
- A channel that runs out of filament during the feed fails the swap with a
  reason that starts with `runout:`.
- A lane that was pulled back stays ready to load, so the head's next swap
  can bring it back.
- The head's sensor is the `[AFC_extruder]`'s `pin_tool_start` or its
  `u1_filament_sensor_name`.
- The BMCU's status-driven lane sync is held while these steps run, as it is
  during a stock load or unload.
- `AFC_BMCU_STOP` also stops a parked swap that is waiting on the BMCU and
  makes the BMCU forget a lane it left waiting at a head.
- With its default timeouts the BMCU's own budget for the background work
  is 179 s (4 s buffer wait, `unload_timeout`, `feed_timeout` plus 5 s, and
  10 s on top).

#### A lane left waiting at the head

If the finish command does not run, the stock `T<n>` still works:

- `T<n>` for the waiting lane continues from where it is: no second feed,
  then the usual load to the nozzle.
- `T<n>` for another lane of that head pulls the waiting lane back first.
  If that fails, the load stops with a message naming the waiting lane.
- After a Klipper restart, or after `AFC_BMCU_STOP`, the BMCU no longer
  knows about the waiting lane. A load of any lane of that head then stops
  before it feeds, reporting filament at the toolhead sensor: pull the
  waiting lane back by hand or with `LANE_MOVE LANE=<lane> DISTANCE=-<mm>`
  and load again. This check reads the head's own sensor too
  (`u1_filament_sensor_name`), which a stock BMCU load on such a head did
  not read before.

## Failures

A background failure never pauses the print by itself. The job stops its own
motor and records the reason; until the finish the lane stays in AFC's
`Tool Unloading` or `Tool Loading` state. The finish command then raises
AFC's normal lane error: the lane is set to `Error` and the print pauses
there. A failure found in a pick with no finish before it is only logged:
the tool change is already under way, and it goes on from the state the job
left, which is true, and stops at AFC's own checks where it must.

| Event | What happens |
|---|---|
| The job fails during its pull-back or its feed | its motor stops, the print goes on, the finish command raises AFC's lane error and the print pauses there. After a failed pull-back the old lane is out of the head in AFC's state: clear its filament as the message says before the tool change loads the new lane, whose load otherwise stops at the unit's checks |
| The job fails during a docked tip form | as above; the outgoing lane is already out of the head in AFC's state, so the message asks for its filament to be cleared before the tool change loads the new lane |
| The dock fails after the move toward the dock (`tip_form: docked`) | the release fails and the print pauses, as a failed unload does. The lane stays loaded in AFC's state with its filament about 17 mm up (the quick pull and the opening retract), still in the gears, as AFC's own unload leaves it when it fails after its tip: the planned `T<n>` of the new lane unloads it first. A `T<n>` of the same lane would find it loaded and print about 17 mm short at first |
| The head is picked up with no finish command while the job runs | the job is not stopped and the print is not paused: the pick waits for the job, with the same time budget as the finish. A job that ended well is closed and the tool change goes on from the waiting lane or the empty head. A job that failed, or ran past the budget and was stopped, is logged and the tool change goes on from the state it left |
| The head is picked up with no finish command after the job has ended | the job is closed and the tool change goes on; a lane that holds its hub occupied is pulled back first |
| The head was used without the finish and without a pick the module saw (on the shuttle, or a lane set loaded in it) | the next parked swap command closes the job the same way, in that command: the lane is backed out of the gears and pulled back first. With another lane loaded in the head since, the job's lane cannot be moved without it: the job is closed and the log says where the lane is and how to clear it |
| The print is paused | the job runs to its end |
| The print is cancelled from the screen or the web interface | the cancel reaches the module before the cancel's own command: a running job stops at its next check, and a finish or a pick waiting for it stops waiting at once (up to the end of a move already sent; for a move the MCU stopped on a switch, its planned end) |
| `AFC_PARKED_SWAP_CANCEL` | a running job stops at its next check and keeps the lane state it reached; a job waiting for its finish is closed, a lane that holds its hub occupied pulled back first |
| The background job does not stop when told to | the finish or the pick waits 10 s more, and always until every move the module itself sent has ended, then goes on |
| Klipper restarts | the unit is told to stop; AFC's saved state holds each completed half |
| A lane of the job runs out | the job fails |
| The feed into the gears is stopped or cancelled part way | the unit is told how far the filament is in the gears (a BMCU; a ViViD keeps no record); the lane stays waiting, not loaded; the job ends cancelled or failed and the tool change takes over. A ViViD lane is left in the gears past its hub, so the next row applies |
| A job stops or fails with its new lane fed past a hub that reads occupied (a ViViD; a lane behind a hub switch) | the finish, or a later pick of the head with no finish, logs where the lane is and closes the job as one waiting for its finish is closed: the lane is backed out of the gears if the job fed it into them, then pulled back to its unit, so the tool change can load it. The print is not paused for it; a pull-back that fails is logged, and the tool change then stops at AFC's hub error. After a cancelled print, or while the unit has not stopped, the lane is left where it is and the log says how to clear it: out of the gears with the extruder first, then back to its unit. A unit that has not stopped is AFC's lane error at the finish, with that text, so the print pauses there instead of at the tool change's hub error |
| No finish runs for a ViViD lane fed into the gears | the module backs it out of the gears with the extruder and the drive in step, then pulls it back behind its load switch |
| A motor is found switched off during the feed into the gears | the feed ends there, the unit is told how far it got, and the job still ends ready: the finish moves `tool_stn` less that length |
| The unit cannot take the filament up for the feed into the gears | the job fails; nothing was fed into the gears |
| Emergency stop | the job stops at its next check |
| AFC or Klipper moves or homes a stepper the job holds (a spool put into another ViViD lane in a pause, `FORCE_MOVE`, a sync to an extruder), or writes its enable line (`M84`, `SET_STEPPER_ENABLE`) | that command waits until the job has ended its move and handed the stepper back, then runs (an enable write goes on at once, after the job's last change on the line); the job fails with the cause, and its report says where its lanes are. See "The guard against a foreign move" |
| AFC's pick of another head switches the job's lanes off | held back while the job holds them; the module switches them off when it hands them back, and the job is not cut |
| AFC is busy with a prep, an eject, a `HUB_LOAD` or a calibration of a lane of the job's units | a release is refused; a running job waits for it before its next window and its next armed move, up to its budget, then fails |
| One of AFC's lane commands for a unit a running job holds (`LANE_MOVE`, `LANE_UNLOAD`, `HUB_LOAD`, `AFC_SELECT_LANE`, `AFC_UNSELECT_LANE`, `AFC_LANE_RESET`) | refused with AFC's error, no pause, which says what the job is doing (pulling a lane back, forming a tip, feeding a lane, pulling a lane back for the stock change): wait for the job or stop it with `AFC_PARKED_SWAP_CANCEL`, then run it again |
| A move toward a switch meets "Communication timeout during homing" or another error of the MCU side | the MCU has stopped the motor, nothing pauses; the rest of that leg runs in chunks, the job's budget grows by them, and `sensor_stops` says why |
| The unit no longer holds the record of the lane the feed left at the head (`parked_swap_holds`, the BMCU after `AFC_BMCU_STOP` or a restart) | the finish loads nothing: it fails with AFC's lane error, which says where the filament is, read from the head's sensor: at it (and how far into the gears, when the job fed it there), or short of it in the tube when the feed met resistance there; and how to clear it, out of the gears with the extruder first; once it is cleared the tool change loads the lane. A job that stopped or failed after its feed is reported the same way at the finish, logged in a pick, and only logged after a cancelled print. A ready job closed with no finish (a pick without one, the finish asked for another lane) logs the same, without a pause |

### Files not written by the Rosetta engine

Put `CHANGE_TOOL_PARKED_FINISH TOOL=<n>` right before `T<n>` in the slicer's
filament change G-code. Without it the swap still completes, but the pick
itself waits for the background work and the load to the nozzle is then the
stock one.
