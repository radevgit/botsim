# botsim-dispatcher

The dispatcher of a fleet server: which robot gets which transport job, and which
robot drives to a charger or a parking place.

Library only; of the botsim crates it depends on `botsim-model` and
`botsim-router` only, reads no files and uses no network. It knows no messages, no
traffic rules and nothing of a simulation. `botsim-server` uses it.

## The interface

The crate root holds the interface, so that another dispatcher can take the
bundled one's place (`Controller::with_dispatcher` in `botsim-server`).

| Trait | Implemented by | |
|---|---|---|
| `Dispatcher` | a dispatcher | takes new jobs, hears how tasks end, and gives out tasks in `dispatch` |
| `Control` | the controller that calls it | who holds a node, what a route costs now; carries out a task |

- The dispatcher gets plain data: what stays the same (`Site`: the layout, what
  each robot type may drive, the lift rides) and every robot as it stands
  (`Robot`). A robot whose report did not arrive for this cycle is not ready (with
  a task: busy) and takes none.
- Time is given in milliseconds (`Cycle::now`) and seconds counted (`Cycle::elapsed`
  for the cycle, `Robot::elapsed` for a robot).
- A task (`Task`) is a route with its purpose: a job, a trip to a charger, or a
  trip to a parking place.
- Dispatching is serial: a task is carried out before the call returns, so the next
  decision sees its effect (`Answer`: taken, refused, or impossible). A job added to a
  parking trip that the traffic rules do not take is answered as impossible: the job is
  the dispatcher's still, and that robot is busy until its trip ends.

## The bundled dispatcher

`baseline::BaselineDispatcher`, kept as the reference:

- Low robots go to free chargers, the nearest pair first (only if charging is
  set). A free robot below the low limit takes no job (S1).
- The oldest job first, to the nearest robot (by route length) that is free or on
  its way to a parking place; ties go to the lower robot number. A job no such
  robot can do does not block the jobs behind it.
- Free robots that got nothing go to free parking places, the nearest pair first.
- Keep-clear areas (W1; the `keep_clear` method of `Control` gives them, by default none):
  a robot without a job, not charging, in a kept-clear area (or waiting there for a
  charger) goes to the nearest free waiting place of its area, before the parking step,
  and waits there. No charge queue: a robot below the low limit tries the chargers again
  each cycle, from wherever it stands. A robot that finds no place is counted once
  (`Counts::no_free_waiting`). The waiting places come from `botsim_model::area::waiting_places`.

A job whose pickup or drop is not a node of the layout stays queued.
