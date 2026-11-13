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
| Background | head docked, another head prints | the old lane is pulled back to its unit, then the new lane is fed to the docked head's sensor and left waiting there |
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
| `selector_chunk` | `5.0` | ViViD: length of one move of the selector cam while its head is docked. The lane's selector switch is read between moves, so the cam stops up to this far past the switch |
| `job_timeout` | `135.0` | Seconds the finish command, or a pick with no finish before it, waits for the background work before it stops it. A unit can report a longer budget of its own (`parked_swap_time_budget`) |
| `tip_form` | `attached` | `attached`: AFC's own tip step with the head still picked up. `docked`: the tip is formed on the docked head, see "The tip formed on the docked head" below. Not yet run on hardware |
| `purge_cmd` | empty | The command the finish purges with, see "The purge into the chute" below. Empty: AFC's own `poop_cmd`, as the stock `T<n>` |

`feed_position`, `forward_distance`, `forward_speed`, `forward_accel`,
`gear_feed_distance`, `far_chunk`, `tip_form` and `purge_cmd` can be set for one extruder
by appending its name as written in `extruders`, for example
`feed_position_extruder3: forward`.

### The purge into the chute (`purge_cmd`)

The finish purges the length it is given (`PURGE_LENGTH`) after the load,
as AFC's stock load does with its `poop_cmd`. The U1 macros' `SNAPMAKER_PURGE`
reads that length as `params['purge_length']`, but Klipper hands every
parameter over with its name in upper case, so the macro never sees it and
always purges its default 60 mm.

With `purge_cmd` set, the finish runs that command in the place of
`poop_cmd`: `<purge_cmd> PURGE_LENGTH=<length> EXTRUDER=<extruder>`, or without
`PURGE_LENGTH` when the finish got none, with AFC's own wipe and kick around
it in AFC's order, under AFC's own `poop`, `wipe` and `kick` settings. Empty,
the finish calls AFC's own purge exactly as before.

The template defines `AFC_PARKED_SWAP_PURGE`, `SNAPMAKER_PURGE` line for line
with one change: it reads the length as AFC's own `Poop.cfg` does,
`params.PURGE_LENGTH`, 60 mm when none is given and no minimum. It uses the U1
macros' `MOVE_TO_DISCARD_FILAMENT_POSITION` and `SNAPMAKER_BRUSH`.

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
| `AFC_PARKED_SWAP_STATUS [EXTRUDER=<name>]` | Reports each extruder's job |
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
the finish purges the length it is given, see "The purge into the chute") and,
per extruder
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
`parked_swap_engage`, `parked_swap_abort`, `parked_swap_time_budget`,
`parked_swap_gripped`, `parked_swap_refusal`, `parked_swap_feed_foreground`,
`parked_swap_gear_follower` and `parked_swap_clear_advice` are optional.
`parked_swap_clear_advice(lane)` returns how to clear a lane a failed job left
in the path, as a clause starting in lower case with no final period; the
finish's message uses it instead of AFC's own advice.

### The tip formed on the docked head (`tip_form: docked`)

Built, not yet run on hardware. With `tip_form: docked` the release does
only what needs the head picked up, and the rest of the unload runs while
another head prints:

- The release: AFC's quick pull of 2 mm, the lane's buffer off, the lane
  synced and selected, the unit's `parked_swap_pre_tip_docked`, then the
  move toward the dock. That move is the first leg of the U1's own park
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
- Only a unit that follows the extruder by itself forms its tip docked: the
  BMCU, in the mode its docked pre-tip set. A unit whose lane has to be moved
  in step (`parked_swap_gear_follower`, the ViViD's drive) forms it attached:
  the next head's pick comes seconds after the release, and AFC switches the
  motors of every lane but the picked head's off at a pick, which would stop
  that lane in the middle of the tip form.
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
  extruder stepper cannot be driven; the head is a ramming toolhead
  (`tool_start: buffer`); `dock_command` is not the U1's `PARK_<extruder>`;
  the U1 has no park position for the head; one of the moves is longer than
  `max_extrude_only_distance`; or a lane's unit cannot follow (its lane has
  to be moved in step, it has only `parked_swap_pre_tip`, whose pause would
  hold the move, or it has no docked pre-tip). This is checked at start-up,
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
  gears (`parked_swap_gear_follower`) has it moved in step.
- Only for a unit that keeps a record of the grip for its own load
  (`parked_swap_gripped`), and only while the lane's hub reads clear: AFC's
  stock load starts only through a clear hub, so a gripped lane behind an
  occupied hub could not be taken over by it. The BMCU's hub is virtual and
  reads clear until the lane is loaded. A ViViD's hub is its load switches,
  so a ViViD lane fed to the head always holds it occupied: the ViViD is not
  fed into the gears.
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
  driven, when the hub reads occupied, or when the unit keeps no grip record.
  The swap then ends as with 0: waiting at the sensor.
- With `feed_position: forward` the value is ignored, with one warning at
  start-up: the head is picked up when it is fed.


### ViViD (`[AFC_vivid]`)

Built, not yet run on hardware. The ViViD's drive and selector are Klipper
steppers, and AFC's own lane moves and homing make the toolhead wait for
them, which would stall the printing head. While the ViViD's head is docked
the module therefore moves them on a motion queue of their own, in short
moves, reading a switch between moves instead of homing. A stop is seen
between two moves, so it can overshoot by one move.

- The release is AFC's own unload of a ViViD head: the lane takes the buffer
  back to its trailing switch, then the extruder retracts `tool_stn_unload`.
- Docked, the lane is pulled back until its load switch clears, in moves of
  `far_chunk` (the hub's `move_dis` by default), at most the hub's
  `afc_unload_bowden_length` plus `homing_overshoot`. A lane pulled a little
  too far only parks further back. If the hub still reads occupied the lane
  is pulled on, up to the hub's unload length. It then goes on by the hub's
  `hub_clear_move_dis`, where a ViViD lane parks, and its drive is switched
  off.
- The selector cam is turned to the new lane in moves of `selector_chunk`
  until that lane's selector switch closes, then by the lane's
  `selector_cal_distance` if one is set.
- The new lane is fed past the hub in moves of the hub's `move_dis`, then up
  the tube: all but `load_undershoot` of the hub's `afc_bowden_length` in
  moves of `far_chunk`, then moves of `short_move_dis` until the head's
  sensor (the buffer's advance switch on a ramming toolhead) triggers. The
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
  before the load), the module first pulls the lane back behind its load
  switch, where a stock load starts from. In a pick or a failed finish this
  runs before the command goes on; otherwise it runs in the background and a
  later pick of the head waits for it. If the pull-back fails the lane stays
  in the tube, and the stock tool change stops with AFC's hub error.
- With `feed_position: forward` only the pull-back runs docked. The feed runs
  at the finish with AFC's ordinary lane moves and homing.
- A ViViD lane is refused when its hub cuts on unload (`cut: True`), when it
  loads direct, when its head has no toolhead sensor, or on a Klipper that
  has `motion_queuing` (the moves need the U1's Klipper).
- `post_unload_macro` is not run for a lane pulled back docked.
- Two docked ViViD heads can move at the same time: each stepper has its own
  motion queue.

#### Tuning the ViViD's speed (`far_chunk`, `selector_chunk`)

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
  (the hub's `afc_unload_bowden_length`) and starts easing its buffer.
- Docked, it waits for the buffer to sit away from its stops, pulls back,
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
| The print is paused | the job runs to its end |
| The print is cancelled from the screen or the web interface | the cancel reaches the module before the cancel's own command: a running job stops at its next check, and a finish or a pick waiting for it stops waiting at once (up to the end of a move already sent) |
| `AFC_PARKED_SWAP_CANCEL` | a running job stops at its next check and keeps the lane state it reached; a job waiting for its finish is closed, a lane that holds its hub occupied pulled back first |
| The background job does not stop when told to | the finish or the pick waits 10 s more, and always until every move the module itself sent has ended, then goes on |
| Klipper restarts | the unit is told to stop; AFC's saved state holds each completed half |
| A lane of the job runs out | the job fails |
| The feed into the gears is stopped or cancelled part way | the unit is told how far the filament is in the gears; the lane stays waiting, not loaded; the job ends cancelled or failed and the tool change takes over |
| A motor is found switched off during the feed into the gears | the feed ends there, the unit is told how far it got, and the job still ends ready: the finish moves `tool_stn` less that length |
| The unit cannot take the filament up for the feed into the gears | the job fails; nothing was fed into the gears |
| Emergency stop | the job stops at its next check |

### Files not written by the Rosetta engine

Put `CHANGE_TOOL_PARKED_FINISH TOOL=<n>` right before `T<n>` in the slicer's
filament change G-code. Without it the swap still completes, but the pick
itself waits for the background work and the load to the nozzle is then the
stock one.
