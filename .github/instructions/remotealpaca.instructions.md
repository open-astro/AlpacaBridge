---
applyTo: "AlpacaCore/src/vendors/remotealpaca/**,AlpacaCore/include/alpacacore/vendor/remotealpaca/**,AlpacaCore/tests/*remotealpaca*,AlpacaCore/tests/fake_alpaca_server.h,AlpacaCore/tests/alpaca_upstream_script.h"
---

### remotealpaca

Devices: ObservingConditions, SafetyMonitor, Rotator, FilterWheel, Switch, Telescope, Focuser, CoverCalibrator, Dome, Camera. The vendor serves a device of an upstream Alpaca server as a proxied device on this server
(`CONTEXT.md`: native device vs proxied device). Its contract is fixed by
[decision 0023](../../docs/decisions/0023-outbound-clients-in-vendor-wrappers.md) and issue #1753; read both before
adding a device type.

No SDK: the wire is the ASCOM Alpaca Device API over `util::HttpClient`, built under `ALPACACORE_ENABLE_REMOTEALPACA`
(needs libcurl). No remotealpaca file names libcurl (decision 0023 rule 2).

What every proxied device shares lives in `UpstreamProxy` (`src/vendors/remotealpaca/upstream_proxy.h`), a member of
each driver (decision 0013 section 5): the self-loop check at Connect, the forwarded Connect and Disconnect, the
branded Name and the Description, the `util::PolledState` frame with the link's fault and loss, the command slot and
the pass-through of upstream errors. A driver keeps its frame and how to measure it, its own reads at Connect, its
commands, its `transition_mutex_` and its `get_connected()`; behaviour that does not fit the shared shape stays in the
driver. A new device type adds a driver over it, not a second copy of these rules. The first InterfaceVersion of the
proxied type that has `Connect` is the driver's (`UpstreamProxy::Setup::platform7_version`): 2 for ObservingConditions,
3 for SafetyMonitor, FilterWheel, Switch and Dome, 4 for Rotator, Telescope, Focuser and Camera, 2 for CoverCalibrator.

#### The upstream client (`RemoteAlpacaClient`, issue #1753 slice 2)

- One client per upstream device. Calls are serialized on the client's own mutex, so a driver's poll and its
  commands never overlap on one upstream device. That mutex is the driver's I/O lock (decision 0016).
- Every call sends the client's own ClientID and the next ClientTransactionID, never a caller's. Parameter names go
  out as the caller writes them, in canonical Alpaca casing.
- A non-zero `ErrorNumber` is thrown unchanged with `<host>:<port>: ` in front of the upstream's message (decision
  0023 rule 5), the message cut to 1 KiB (`clipped()`), as is every other upstream text an error quotes. Every other failed call is a `RemoteTransportError` (`DriverException`); the driver decides whether
  it is a lost link (`NotConnected`) or one failed call. A refused connection (`util::HttpConnectRefused` from the
  seam, `ECONNREFUSED` on the connect) is the subclass `RemoteConnectRefused`; an unreachable host, a timeout and a
  dropped connection are not.
- `get_utc_time()` reads the ASCOM `CCYY-MM-DDThh:mm:ss[.fff][Z]` form and refuses a year outside 1678 to 2261
  (the span of the int64 nanosecond `system_clock`, #3215) as any malformed date: a `RemoteTransportError`.
- The reply's JSON is read by the wrapper's own reader in `remote_alpaca_client.cpp`; no JSON type leaves the wrapper
  (decision 0013 section 4). The per-call timeout is `kRemoteCallTimeout` (5 s), not a config field.
- `get_image_array()` (the Camera, #2703) is the one call that does not hold the client's mutex across its request (rule
  6): it takes its ClientTransactionID under it and then runs beside the other calls, since a full frame can take a
  minute and the poll would wait that long, its frame aging past the loss bound. It GETs `imagearray` with
  `Accept: application/imagebytes` through `util::HttpClient::get_with()` (its own body cap and timeout) and decodes
  ImageBytes (Byte, Int16, UInt16, Int32, and UInt32 up to the Int32 range; rank 2, or rank 3 with three planes) from
  the wire's x-major order into the row-major `ImageArray`. A JSON reply is read for its `ErrorNumber` only: a JSON
  image is a transport error (a full frame as JSON text is far too large to parse here). Its optional `util::HttpAbort`
  ends the call from another thread within about a second (`RemoteCallAborted`, issue #3924); that is not a
  `RemoteTransportError`, so no driver takes it as a failed call or a lost link.

#### The ObservingConditions proxied device (issue #1753 slice 3)

Config (`remotealpaca_fields.h`, the same four fields for every proxied device type): `upstreamHost` (a name or an IP address, no scheme), `upstreamPort` (1 to 65535,
32323 by default), `upstreamDeviceNumber` (the upstream's own number, 0 to 2147483647) and `pollPeriodSeconds` (1 to
60, 2 by default). The factory refuses each out of range with `InvalidValue`, from both config sources.

- **Self-loop (decision 0023 rule 4).** The factory is a `bind` hook: an upstream whose host resolves to one of this
  server's listening addresses on its port is refused at configure (`BindContext::listen_addresses`, filled by the
  router from the port the server listens on; the listener binds the wildcard, so every local and loopback address
  counts) and again at every Connect (`self_loop.cpp`), with a text that names the loop. Resolving a name waits on the
  system resolver.
- **Connect** reads `InterfaceVersion`, forwards `Connect` (Platform 7, then waits for the upstream's `Connecting` to
  read false, at most 30 s) or `Connected=true` (an older upstream), checks `Connected`, reads `Name` and
  `Description` (served from then on) and asks each sensor once: an upstream `NotImplemented` (0x400) marks the
  sensor missing, and its getters, `TimeSinceLastUpdate` and `SensorDescription` answer that error unchanged. Then it
  measures the first frame, so the getters answer when Connect returns. A failure after the forwarded Connect
  forwards Disconnect. Disconnect is forwarded too, unless the link was lost. `UniqueID` is the router's stored ID.
- **Snapshot (decision 0010).** The poll measures every sensor the upstream has, each sensor's
  `TimeSinceLastUpdate`, the empty-name one and `AveragePeriod` into `util::PolledState` (rule 7, #2496), once per
  poll period, start to start; `max_age` is two periods. The driver holds no `PolledLinkHealth`, poll slot or loss
  latch of its own. A stale frame is served, never refused: the sensor getters, `AveragePeriod` and
  `TimeSinceLastUpdate` (the upstream's value plus the frame's age on the task clock). `SensorDescription`, `Name` and
  `Description` are read at Connect. `SensorDescription` keeps the last Connect's answer after a Disconnect or a loss,
  and is `NotConnected` until a Connect has read the sensors (#3922). An upstream error on one member is kept in the
  frame and thrown unchanged by its getter; it is an answer, not a failed poll. `DeviceState` is the base class's, from
  the same getters: the upstream's values, omitted while this server's link is faulted and empty while it is lost (the
  base class is `final`, so no extra member is added).
- **Link (decision 0009).** A poll with no usable reply is one failed exchange; three in a row latch the fault
  (`Connected` stays true, the frame is refused with `DriverException`, the next good poll clears it), and a fault
  standing, or a frame no poll or `Refresh` refreshed, for `max(util::kLinkStalenessBound, 3 x poll period)` (the
  module's `loss_bound`) is a lost link. A
  refused connection on the poll or a command is a lost link at once; on the Connect it fails the Connect, and the link
  was never up. Lost: `Connected` false, members
  `NotConnected`, `DeviceState` empty, the poll ends, the frame is no longer served; `get_link_fault()` keeps the reason until
  the next Connect or Disconnect, and the poll after a loss a getter found asks the upstream nothing, so an answer
  cannot replace that reason; only the client's Connect relinks. The loss is stamped once on the task clock
  (`util::LinkLostStamp` in the shared `UpstreamProxy`, #3251) and the next Connect consumes it; nothing reads it yet.
- **Commands.** `Refresh` (forwarded, then a new frame measured and published through the module, so its
  `measured_at` is the Refresh's; it does not feed the fault latch) and an `AveragePeriod` write (forwarded, then
  written through to the frame) run as bodies in a command `util::AsyncOperation` slot; the caller waits for the body and gets
  its error unchanged. Commands of every proxied device are serialized in caller order (`UpstreamProxy`'s command order
  mutex, a `util::FifoMutex` held by the caller across the start and the wait), so a later command never reaches the upstream before an
  earlier one whose body the slot superseded but did not stop. A transport failure there is `DriverException`, or `NotConnected` when the link is lost.
- **A command that a Disconnect overtook is never sent, a stop always is** (every device, issue #3918). A body sends its
  PUT with `UpstreamProxy::checked_put()`, which refuses it (`NotConnected`) from the start of a Disconnect
  (`DisconnectScope`), and in a later connect session than the one the command came in. A command that needs two PUTs
  checks before the first only. HaltCover, the Focuser's and Rotator's Halt, the Dome's AbortSlew and the Telescope
  destructor's jog stops use `UpstreamProxy::put_stop()`, which sends a stop with no usable reply again, three tries of
  2 s in all, because nothing repeats those later (#4013, #4074): an upstream error answer is an answer and is not
  tried again, and a refused connection is a lost link and is not tried again. The other stops use a plain
  `client().put()`: the Telescope's AbortSlew and `MoveAxis(axis, 0)`, AbortExposure, StopExposure and CancelAsync. A stop
  that arrives while the Disconnect joins the slot waits for the join (`slot_gate_`) and then goes out. A new command
  uses `checked_put()` unless it only stops something, and gets a row in
  `test_remotealpaca_commands_after_disconnect.cpp`.
- Actions and `Command*` are not forwarded (`ActionNotImplemented`, `NotImplemented`).

#### The SafetyMonitor proxied device (issue #1753 slice 4)

The same config, self-loop check, Connect (Platform 7 is `ISafetyMonitorV3`; a version 1 or 2 upstream gets
`Connected=true`), branded Name, snapshot, poll and link rules as the ObservingConditions device, with the same loss
bound. The Connect reads nothing of its own: the first frame is `IsSafe`, a value or the upstream's error. `IsSafe`:

- connected and not faulted: the frame's value, or the upstream's error unchanged (decision 0023 rule 5). A stale
  frame is served, never refused (decision 0010 rule 6): the upstream's last answer stands until the loss bound;
- faulted (latched, not yet lost): `DriverException` with the fault text, as every served getter (decision 0009 rule
  1); `DeviceState` then omits `IsSafe`, so it is empty;
- lost (a refused connection, a fault or a frame no poll refreshed past the loss bound, found by the poll or by the
  `IsSafe` read itself): `false`, with no exception (decision 0009 rule 3, #1753): a lost link never reads safe, and an
  observatory that polls `IsSafe` closes rather than stops on an error. `Connected` is false and `DeviceState` empty,
  as for every lost link (also the `DeviceState` read that finds the loss: the base checks `Connected` again after
  `IsSafe`), and `get_link_fault()` keeps the reason;
- never connected, connecting (a Connect, also one after a loss, ends the kept reason), after a Connect that failed
  (also one after a loss, while the upstream still refuses) or disconnected by the client: `NotConnected`, as every
  member.

It has no command: nothing runs in the command slot. Actions and `Command*` are not forwarded.

#### The Rotator proxied device (issue #1753 slice 5, #2708)

The same config, self-loop check, Connect (Platform 7 is `IRotatorV4`; a version 3 or older upstream gets
`Connected=true`), branded Name, snapshot, poll and link rules as the ObservingConditions device, with the same loss
bound.

- **Connect** reads `CanReverse` and `StepSize` once, each a value or the
  upstream's error (`StepSize` is often `NotImplemented`, served unchanged). They are static metadata: they keep
  answering while the link is faulted. `CanReverse` also answers while disconnected: the last Connect's value, true
  before any.
- **Members by version.** An `IRotatorV1` or `V2` upstream has no `MechanicalPosition`, `MoveMechanical` or `Sync`
  (IRotatorV3 added them, `UpstreamProxy::upstream_interface_version()` says which the upstream is): each answers
  `NotImplemented` naming the upstream's version, after the connection check, and
  is never called, so an older server that answers an unknown member with HTTP 400 does not fail the poll.
- **Snapshot.** The frame is `IsMoving`, `Position`, `MechanicalPosition`, `TargetPosition` and `Reverse`, each a value
  or the upstream's error. A stale frame is served, never refused (decision 0010 rule 6): each getter answers the last
  poll's value until the loss bound. A latched fault refuses the frame with `DriverException`. `DeviceState` is the
  rotator base's, from the same getters, its `TimeStamp` the frame's age (`device_state_age()`).
- **Moves** (`Move`, `MoveAbsolute`, `MoveMechanical`): a NaN or infinite angle is `InvalidValue` before the
  connection check; a finite one goes to the upstream as given, which judges its range (its `InvalidValue` passes
  through). Refused while the link is faulted. The body forwards the move and writes `IsMoving` true through:
  `MoveAbsolute` and `MoveMechanical` always (the frame's angle can be a poll period old, so it cannot say the rotator
  is already there), a relative `Move` unless its offset is 0 (that one leaves the polled value: an earlier move may
  still run). Then it reads the upstream's `TargetPosition` and writes it through. A read with no usable reply leaves `TargetPosition` to the next
  poll and does not fail the move. A move whose own reply is lost (`RemoteReplyLost`) throws and also writes `IsMoving`
  through (#3922); one that was not sent (`util::HttpNotSent`), or that the upstream answered with an error, writes
  nothing. `Position` stays the measured one until the next poll.
- **Sync** is forwarded (the upstream keeps the offset; this driver stores none, so decision 0018 rule 4 has nothing to
  move) and writes `Position` through. The **Reverse** write is forwarded and written through. Both are refused while
  faulted. The upstream decides what Reverse does to `MechanicalPosition`
  ([ascom-contract](ascom-contract.instructions.md#rotator-reverse-and-mechanicalposition-all-rotator-drivers)).
- **Halt** is forwarded even while the link is faulted: the safety stop is refused only for a lost link
  (`NotConnected`). One with no usable reply is sent again (`put_stop()`), three tries of 2 s in all, then raised; an
  upstream error answer or a refused connection is not tried again. Its body writes `IsMoving` false through. A Halt
  sent while a move's body runs waits for it (the caller order above), so it reaches the upstream after the move.
- The `TargetPosition` PUT (this server's extension; IRotatorV4 has it read-only) is `NotImplemented` (0x400) once connected:
  the upstream has no member to take it.
- A refused connection on any command is a lost link at once; another call with no reply is `DriverException`.
  Actions and `Command*` are not forwarded.

#### The FilterWheel proxied device (issue #1753 slice 5, #2706)

The same config, self-loop check, Connect (Platform 7 is `IFilterWheelV3`; a version 1 or 2 upstream gets
`Connected=true`), branded Name, snapshot, poll and link rules as the ObservingConditions device, with the same loss
bound. Every FilterWheel member exists in every interface version, so none maps to `NotImplemented` by version.

- **Connect** reads `Names` and `FocusOffsets` once (`RemoteAlpacaClient::get_int_list` reads the offsets). Every
  IFilterWheel has both, so an upstream error on either fails the Connect with that error unchanged, as does a wheel
  with no slot. The slot data lives in `util::FilterWheelSlots` (the shared FilterWheel rule), with the upstream's
  slot count published: the upstream's lineup replaces what this server held at each Connect (a delta from the
  native wheels, whose config wins over what the wheel stores: a proxied wheel has no lineup config, the upstream's
  is the wheel's). A names or offsets write (the AlpacaBridge PUT extension) changes this server's copy only, never
  the upstream's, and is checked against the count while connected; a lost link keeps the count until the
  Disconnect, which clears it.
- **Snapshot.** The frame is `Position`, a value or the upstream's error: -1 while the upstream's wheel moves, as it
  reports. A stale frame is served; a latched fault refuses it with `DriverException`. `Names` and `FocusOffsets`
  keep answering while faulted and while disconnected. `DeviceState` is the filter wheel base's, its `TimeStamp` the
  request time (the base has no `device_state_age()`).
- **Position write.** A negative slot is `InvalidValue` before the connection check, a slot past the count
  `InvalidValue` once connected. It is refused while the link is faulted. Its body forwards the write and writes
  `Position` -1 through, even for the slot the last poll saw (another client may have turned the wheel since), so a
  client reads the move at once; the next poll reports where it landed, and an upstream error on the write passes
  through. Writes reach the upstream in caller order (the caller order above): a second write sent while the first
  one's body runs waits for it. A refused connection is a lost link at once; another call with no reply is `DriverException`. Actions and `Command*` are not forwarded.

#### The Switch proxied device (issue #1753 slice 5, #2709)

The same config, self-loop check, Connect (Platform 7 is `ISwitchV3`; a version 2 upstream gets `Connected=true`),
branded Name, snapshot, poll and link rules as the ObservingConditions device, with the same loss bound.

- **Connect** reads `MaxSwitch`, then for each switch its name, description, `MinSwitchValue`, `MaxSwitchValue`,
  `SwitchStep`, `CanWrite` and (`ISwitchV3`) `CanAsync`, each a value or the upstream's error, served unchanged. They
  are static metadata: they keep answering while the link is faulted. An upstream error on `MaxSwitch`, or a count
  outside 0 to `kMaxProxiedSwitches` (64), fails the Connect.
- **Snapshot.** The frame is `GetSwitch` and `GetSwitchValue` of every switch, and `StateChangeComplete` of each switch
  whose `CanAsync` the Connect did not read false (a `CanAsync` that did not read says nothing about the switch, so
  the upstream is asked); a switch that is not asynchronous changes within its write, so its `StateChangeComplete` is
  true. A two-state switch (`MaxSwitchValue` one `SwitchStep` above `MinSwitchValue`, all
  three read at Connect) has its `GetSwitch` derived from its `GetSwitchValue` (#2796): true at the maximum, false at
  the minimum (ASCOM `SetSwitch`: on is `MaxSwitchValue`, off is `MinSwitchValue`), and the poll does not ask it. A
  value between the ends or an upstream error on the value, and every multi-state switch (ASCOM leaves an intermediate
  value's `GetSwitch` to the driver), ask the upstream's `GetSwitch`. The poll is therefore one call per two-state
  switch and two per other switch, plus one for an asynchronous switch, one at a time on the client's mutex, which is
  why `MaxSwitch` is bounded: at 64 switches, from 64 calls (a bank of synchronous two-state switches) to 192 (every
  switch multi-state and asynchronous). A poll that takes longer than the poll period logs one WARN per Connect, with
  the measured time and the switch count, on the task clock; the poll then skips the ticks it ran over. A stale frame
  is served; a latched fault refuses it with `DriverException`. `DeviceState` is the switch base's, from the same
  getters, its `TimeStamp` the frame's age (`device_state_age()`).
- **Ids and values.** A negative id and a non-finite value are `InvalidValue` before the connection check; an id at or
  past `MaxSwitch` and a value outside the switch's range are `InvalidValue` after it, with nothing sent.
- **Writes** (`SetSwitch`, `SetSwitchValue`, `SetAsync`, `SetAsyncValue`, `SetSwitchName`) are refused while the link
  is faulted, run in the command slot in caller order (the proxy's command order), and pass the upstream's refusal (a
  read-only switch) through unchanged. Each write-through sets only what that write set, from its own arguments and
  the switch's static range, never from a frame read before the command: `SetSwitch` writes `GetSwitch` and
  `GetSwitchValue` (the range's end), `SetSwitchValue` writes `GetSwitchValue` and `GetSwitch` (true above the
  minimum), `SetAsync` and `SetAsyncValue` write `StateChangeComplete` false for an asynchronous switch (the poll then
  measures the upstream's change), and `SetSwitchName` replaces the name the Connect read.
- **ISwitchV2 upstream.** It has no asynchronous members (`UpstreamProxy::upstream_interface_version()` says which the
  upstream is): `CanAsync` is false without asking it, `StateChangeComplete` is true, and `SetAsync` and
  `SetAsyncValue` are `MethodNotImplemented` with nothing sent, and so is `CancelAsync`.
- **`CancelAsync`** (ISwitchV3, `PUT` only) is forwarded: the upstream runs the change, so only it can stop it. It
  refuses a negative id, then `NotConnected`, then an id at or past `MaxSwitch`, then an ISwitchV2 upstream; it is
  not refused while the link is faulted (a stop, like the Focuser's Halt), runs in the command slot in caller order,
  and passes the upstream's refusal through unchanged. A switch whose `CanAsync` is false is forwarded too (the
  member is mandatory, so the upstream answers it). For an asynchronous switch the write-through makes
  `StateChangeComplete` raise `OperationCancelled` (`0x40E`) until the next `SetAsync` or `SetAsyncValue`; the poll
  then serves the upstream's own answer. The router's `GET` on `cancelasync` (this server's extension) cancels
  nothing: `NotImplemented`. Every other Switch driver answers `NotImplemented` from the `SwitchDriver::cancel_async()`
  default after the id and connection checks.
- A refused connection on a write is a lost link at once; another call with no reply is `DriverException`. Actions and
  `Command*` are not forwarded.

#### The Telescope proxied device (issue #1753 slice 5, #2710)

The same config, self-loop check, Connect (Platform 7 is `ITelescopeV4`; an `ITelescopeV3` upstream gets
`Connected=true`), branded Name, snapshot, poll and link rules as the ObservingConditions device, with the same loss
bound. The mount rules apply on top (AGENTS.md: ConformU telescope runs on a bare mount only, also through a proxy).

- **Connect** refuses an upstream older than `ITelescopeV3` (every Alpaca telescope is V3 or later; V4 added only the
  members this server answers itself), then reads once, each a value or the upstream's error: every `Can*` but
  `CanSlew` and `CanSlewAltAz`, `CanMoveAxis` and `AxisRates` for axes 0 to 2, `AlignmentMode`, `EquatorialSystem`,
  the optics, the site, `TrackingRate`, `TrackingRates`, the rate offsets, the guide rates, the targets,
  `DoesRefraction` and `SlewSettleTime`. They answer while the link is faulted. This server's writes forward them and
  write them through; a change another client makes upstream shows at the next Connect. The `Can*` getters answer
  while disconnected (the last Connect's answer, false before any) under one state-lock hold.
- **Snapshot.** The frame is the twelve ITelescopeV4 `DeviceState` members, twelve GETs per poll: `RightAscension`,
  `Declination`, `Altitude`, `Azimuth`, `SiderealTime`, `UTCDate`, `Slewing`, `Tracking`, `AtPark`, `AtHome`,
  `SideOfPier`, `IsPulseGuiding`. With the upstream's `CanPulseGuide` false, `IsPulseGuiding` is never asked (eleven
  GETs) and is `PropertyNotImplemented` here, whatever the upstream would say, as for the Camera (#4022). `UTCDate` is a `util::UtcOffset` anchored where the poll read it, or where this
  server wrote it (decision 0014). An upstream `UTCDate` outside the years 1678 to 2261 (the span of the int64
  nanosecond `system_clock`, #3215) is refused with `DriverException`, as any malformed date; `SiderealTime` is served advanced by the frame's age. A stale frame
  is served; a latched fault refuses it; `DeviceState` is the telescope base's, its `TimeStamp` the frame's age.
- **Rate offsets (#2923).** The frame is up to a poll period old, so ConformU's extended `RightAscensionRate` and
  `DeclinationRate` tests (two reads 10 s apart) measured the rate short by the frame's age at the second read (12 to
  16 % at the 2 s poll). While this server's stored offsets are non-zero, `RightAscension` and `Declination` (and
  `DeviceState` with them) serve the shared rate-offset model (`util::RateOffsetModel`, `util/rate_offset_model.h`):
  the frame's position at its `RightAscension` GET (`Frame::position_at`) plus the offsets times the time since.
  `RightAscensionRate` is seconds of RA per sidereal second and `DeclinationRate` arcseconds per SI second. The model
  runs only while the frame says `Tracking` true, `Slewing`, `IsPulseGuiding` and `AtPark` false (an upstream whose
  `CanPulseGuide` is false is never guiding), no GoTo, Park,
  FindHome, flip or `MoveAxis` of this server runs, `TrackingRate` is sidereal, and the frame is not stale (decision
  0010 rule 6: a stale frame is served as it is); otherwise the frame is served as read. Before a
  `RightAscensionRate`, `DeclinationRate` or `TrackingRate` write goes out, the model re-anchors at the position the
  old offsets reached, and that time becomes the floor: a frame whose position was read before it does not anchor
  the model, and every frame read after it does (no step guard: an upstream's position has no known step). A slew,
  Park, FindHome, flip, `MoveAxis` start or stop, `PulseGuide`, `AbortSlew`, a `Tracking` write and `SyncToAltAz` drop
  the anchor; the coordinate syncs anchor at the synced position while an offset runs; Connect and Disconnect clear
  it. An offset another client sets upstream is not seen until the next Connect (the rates are read at Connect), so
  the model runs on this server's offsets; each fresh frame re-anchors it, which bounds the error to one poll period.
  While the model runs, `Altitude` and `Azimuth` move with it (#2968): the frame's value plus the change from the
  frame's position at the frame's `SiderealTime` to the model's position at the served `SiderealTime`, both through
  `util::alt_az_from_ra_dec` at the site latitude; with no `SiteLatitude` or `SiderealTime` value, the frame as read.
- **Commands** refuse in the gate's order (`util/telescope_command_gate.h`): the argument ranges every telescope
  shares (`InvalidValue`), connected, the link fault; the upstream judges parked, Tracking and its own ranges, and its
  error passes through. The async slews, `Park`, `FindHome`, a `SideOfPier` write and a non-zero `MoveAxis` write
  `Slewing` true through; only a poll writes it false, never a fault or a loss. `PulseGuide` is `MethodNotImplemented`
  after the connection check, with nothing sent, where the Connect read `CanPulseGuide` false (#4022; one that did not
  read is forwarded); else it writes `IsPulseGuiding` true, `Unpark` `AtPark` false, the syncs the synced position; a coordinate slew or sync reads the upstream's targets
  back (a read with no reply leaves them). `DestinationSideOfPier` is a live upstream GET in the command slot, so it
  can queue behind a slow motion PUT (each call is bounded by the 5 s per-call timeout).
- **Stops.** `AbortSlew` and `MoveAxis(axis, 0)` are forwarded even while the link is faulted (refused only for a lost
  link); `AbortSlew` leaves `Slewing` to the poll (ITelescopeV4: true until the motion stopped).
- **Not proxied:** the synchronous slews (`SlewToCoordinates`, `SlewToTarget`, `SlewToAltAz`) answer
  `NotImplemented` after their argument and connection checks, and `CanSlew` and `CanSlewAltAz` read false
  (ITelescopeV4 deprecates them, and an Alpaca mount should not implement them). The optics setters (config
  injection) are `NotImplemented`: the optics are the upstream's.
- **MoveAxis cap.** A non-zero `MoveAxis` starts a per-axis slot body (`util::run_verified_stop()`,
  `util::kMaxMoveAxisDuration`), because the upstream may cap nothing. Its verified stop sends `MoveAxis(axis, 0)` as
  a command (caller order) and reads `Slewing`, `RightAscension` and `Declination` live from its own thread; while
  the other axis runs this server's `MoveAxis`, `Slewing` reads stopped for it and the other coordinate is pinned. The
  outcome is kept for `Slewing` until the next motion command or Connect. It starts inside the move's command body
  and stops at its deadline only an axis this server still moves. A renewal supersedes it, a stop or `AbortSlew` the
  upstream took cancels it, Connect and Disconnect join it before the command slot. A cap that cannot start fails the
  `MoveAxis` after a stop. When its stop is refused and a live `AtPark` reads true, the cap ends the jog with no outcome
  (#4022): a parked mount runs no `MoveAxis`, so another client stopped it.
- **An axis stays this server's jog until a stop of it is taken** (#3905, #4013). `axis_moving_` and the lease book
  entry end together, in `end_jog_locked()` only: after `MoveAxis(axis, 0)` or `AbortSlew` with no error answer, a
  cap stop that verified, a command that replaced the jog, or a relink or cap stop refused by a mount whose live
  `AtPark` reads true. Any other cap stop that did not verify keeps both and stores
  only the error for `Slewing`; so does an emergency stop, a client's stop or the stop after a `MoveAxis` with no
  reply that gets an error answer or none. There is no cap after a failed cap stop or emergency stop: the next
  `MoveAxis`, stop, replacing command, Disconnect, removal or relink ends the jog. The end of a session clears
  `axis_moving_` too, after the Disconnect's stops or with the relink stop owed.
- **A time limit's stop is owed until it is known to have worked** (#4421; fake-only). An upstream can answer a stop
  and turn on, and do the same with the next one. `limit_stop_unverified_` (per axis) is set as the cap's stop goes
  out, so a Disconnect during the check counts. A session that ends with it set, by a Disconnect or a lost link, owes
  the relink stop below.
  - It ends with a verified check, with a GoTo, `Park` or `FindHome` the upstream took, and with a non-zero `MoveAxis`
    of that axis that the upstream took and whose cap started. The stop of a cap that could not start is only answered,
    so it settles nothing. The new `MoveAxis` marks the axis as its own again once its cap has replaced the older
    one, whose check can end the jog until then. A `SideOfPier` write does not end it: an upstream that is on that side already (OnStep's
    driver, for one) answers and moves nothing.
  - The stop that ends the `MoveAxis` after it (`MoveAxis(axis, 0)`, `AbortSlew`, the one before a replacing command, the
    Disconnect's) leaves it set. From then on the polls end it, by the test of the stop check
    (`settle_limit_stops_locked()`): two still positions read after that stop, and `Slewing` false. `Slewing` false alone
    is no proof, since an upstream may not count a `MoveAxis` as a slew. No poll ends it for axis 2, which
    `RightAscension` and `Declination` do not show, nor while `RightAscension` drifts with Tracking off at a poll period
    of 2 s or more.
  - While the jog is still this server's (no stop or replacing command was taken since the limit's stop), no poll ends
    it, also when the axis has come to rest since.
  - A relink stop the upstream took ends it. One that was refused, or that got no reply, leaves it set. So does the cap
    that the Connect then starts for that axis (below), until the check of that cap verified its stop.
  - A relink or cap stop refused by a mount whose live `AtPark` reads true ends it (#4022): a parked mount runs no
    `MoveAxis`.
- **Relink stop.** A link lost while this server's GoTo, Park, FindHome, flip or `MoveAxis` ran (and no poll since
  read `Slewing` false), or while any axis ran this server's `MoveAxis`, owes the stop, as does an unverified time limit
  stop (above) at the end of any session (`util::RelinkMotionStop`, kept across a Disconnect): the next Connect sends
  `AbortSlew` and `MoveAxis(axis, 0)` on every movable axis before the first frame, whatever `Slewing` reads. An
  upstream error answer counts as sent; a call with no reply fails the Connect and keeps it owed. An axis that was this
  server's jog or had an unverified time limit stop (`relink_axes_`) and whose `AbortSlew` and `MoveAxis(axis, 0)` were
  both refused stays its jog in the new session, with the normal cap, which the Connect starts
  (#4022), unless a live `AtPark` then reads true (an error or no reply is not parked): the axis is then no jog, and no
  cap starts. A cap that cannot start fails the Connect, and a Connect that fails after the refused stops still owes them.
  A stop the upstream took takes the axis out of `relink_axes_` at once, and a Disconnect's stop that was taken ends the
  jog although another axis's stop owes the relink stop, so no later relink takes it for a jog (unless its time limit's
  stop is unverified). A motion PUT makes the motion this server's before it goes out (a PUT with no reply may
  have started the mount); only an upstream error answer gives it back. A `MoveAxis` PUT with no reply also gets a
  best-effort stop at once, and stays capped when that stop is refused or gets no reply either.
- **Disconnect** stops each axis this server's `MoveAxis` still runs, before the forwarded Disconnect. The stops run
  as a command, so they queue behind a move already sent; from the Disconnect's start every other body refuses its
  PUT (`checked_put()`, `require_sendable()` in `owned_motion()`), and the caps are joined after the stops. The first stop with no reply owes the relink stop. `AbortSlew` and
  `MoveAxis(axis, 0)` cancel a cap only once the upstream took the stop.
- **Removal and service shutdown** reach the driver only through its destructor (#4013). After it joined the
  connection task, the caps, the poll and the command slot, it stops each axis this server's `MoveAxis` still runs, on
  its own thread and only while connected (a latched fault does not hold the stop back). No Connect follows that could
  send a lost stop again, so it uses `put_stop()`: three tries for the first axis with no reply, then one for each axis
  after it, so at most 10 s for three axes, after the calls the joins waited for. It forwards no Disconnect, as the
  other proxied devices do not.
- **A command that replaces a jog stops it first** (#3905): a GoTo, `Park`, `FindHome` or `SideOfPier` write sends
  `MoveAxis(axis, 0)` for each axis this server moves and ends its cap, then its own PUT (`replacing_motion()`). So no
  cap, Disconnect or removal sends a jog's stop during the new motion. A stop with no reply fails the
  command, and the jog stays as it was. So does a stop the upstream refuses, unless a live `Slewing` then reads false:
  some upstreams may refuse to stop an axis that no longer moves, and that must not refuse every later command. The
  jog then ends only when the upstream takes the command.

#### The Focuser proxied device (issue #1753 slice 5, #2707)

The same config, self-loop check, Connect (Platform 7 is `IFocuserV4`; a version 3 or older upstream gets
`Connected=true`), branded Name, snapshot, poll and link rules as the ObservingConditions device, with the same loss
bound.

- **Connect** reads `Absolute`, `MaxStep`, `MaxIncrement`, `StepSize` and `TempCompAvailable` once, each a value or the
  upstream's error (an upstream that lacks one, `StepSize` most often, answers `NotImplemented`, served unchanged).
  They are static metadata: they keep answering while the link is faulted. `Absolute` also answers while
  disconnected: the last Connect's value, true before any.
- **Snapshot.** The frame is `IsMoving`, `Position`, `Temperature` and `TempComp`, each a value or the upstream's
  error. A stale frame is served, never refused (decision 0010 rule 6): each getter answers the last poll's value until
  the loss bound. A latched fault refuses the frame with `DriverException`. `DeviceState` is the focuser base's, from
  the same getters, its `TimeStamp` the frame's age (`device_state_age()`).
- **Move** clamps an absolute target to `0..MaxStep` (#2028; `with_clamping_focuser` in the sweep) and sends a relative
  step as given. It is refused while the link is faulted. Its body forwards `Move` and writes `IsMoving` true through:
  always for an absolute Move (the frame's `Position` can be a poll period old, so it is no evidence the target is
  reached), and for a relative step that is not 0. A step of 0 leaves the polled value, since an earlier move may still
  run. A lost reply is as for the rotator's moves. `Position` stays the measured one until the next poll.
- **Halt** is forwarded even while the link is faulted: the safety stop is refused only for a lost link
  (`NotConnected`). One with no usable reply is sent again (`put_stop()`), three tries of 2 s in all, then raised; an
  upstream error answer or a refused connection is not tried again. Its body writes `IsMoving` false through. A Halt
  sent while a Move's body runs waits for it (the caller order of `run_command()`), so it reaches the upstream after the
  Move.
- **TempComp write** is forwarded (the upstream refuses it with its own error when it has no compensation), refused
  while faulted, and written through on success.
- A refused connection on any of the three is a lost link at once; another call with no reply is `DriverException`.
  Actions and `Command*` are not forwarded.

#### The Camera proxied device (issue #1753 slice 5, #2703)

The same config, self-loop check, Connect (Platform 7 is `ICameraV4`; a version 3 or older upstream gets
`Connected=true`), branded Name, snapshot, poll and link rules as the ObservingConditions device, with the same loss
bound. The upstream runs the exposure: no exposure body runs here, so there is no capture session (decision 0020).

- **Connect** reads the sensor (sizes, bins, pixel sizes, the `Can*` flags, the exposure, gain and offset limits and
  lists, `ReadoutModes`, `SensorName`, `SensorType`, `MaxADU`, `ElectronsPerADU`, `FullWellCapacity`, `HasShutter`,
  the Bayer offsets) and the client's settings (`BinX`/`BinY`, `NumX`/`NumY`, `StartX`/`StartY`, `Gain`, `Offset`,
  `ReadoutMode`, `FastReadout`, `CoolerOn`, `SetCCDTemperature`, `SubExposureDuration`) once, each a value or the
  upstream's error. Both keep answering while the link is faulted. The settings are written through by this server's
  writes and are not polled: a change another client of the upstream makes shows at the next Connect. The `Can*`
  flags also answer while disconnected: the last Connect's value, false before any. Connect also asks
  `CCDTemperature`, `CoolerPower`, `HeatSinkTemperature` and `IsPulseGuiding` once: an upstream `NotImplemented`
  leaves that member out of the poll, its getter answering that error unchanged. With the upstream's `CanPulseGuide`
  false, `IsPulseGuiding` is never asked and is `PropertyNotImplemented` here, whatever the upstream would say (#3922).
- **Members by version.** ICameraV2 added the Bayer offsets, `CanFastReadout`, `ExposureMax`/`Min`/`Resolution`,
  `FastReadout`, `Gain*`, `Gains`, `PercentCompleted`, `ReadoutMode(s)`, `SensorName` and `SensorType`; ICameraV3
  `Offset*`, `Offsets` and `SubExposureDuration`. An older upstream is never asked them: each answers `NotImplemented`
  naming the upstream's version (`CanFastReadout` reads false).
- **Snapshot.** The frame is `CameraState`, `ImageReady`, `PercentCompleted` (asked only while the sampled
  `CameraState` is Exposing), `CCDTemperature`, `CoolerPower`, `HeatSinkTemperature`, `IsPulseGuiding` and
  `LastExposureDuration`/`LastExposureStartTime` (asked when `ImageReady` turns true, and in the Connect's first frame;
  otherwise carried over). Two to seven calls a poll; five on a cooled camera with no heat-sink sensor, idle. A stale
  frame is served; a latched fault refuses it with `DriverException`. `DeviceState`'s `TimeStamp` is the frame's age
  (the camera base's `device_state_age()`). The upstream's `InvalidOperation` on `ImageArray` and `LastExposure*` is
  flagged asked too early (#1167, #2182), and so is `PercentCompleted`'s refusal outside Exposing (#3570).
- **StartExposure** follows the camera argument order: the duration (`util::check_exposure_duration`), the connection,
  `ExposureMin`/`ExposureMax` as the Connect read them (`util::exposure_microseconds`: below the minimum runs at it).
  The frame against the sensor and an exposure already running are the upstream's to judge (its `InvalidValue` or
  `InvalidOperation` passes through): the settings held here may be stale. Refused while faulted. The body writes
  `CameraState` Exposing, `ImageReady` false and `PercentCompleted` 0 through; only the poll writes `ImageReady` true.
- **Setters**: each static check (`util::check_bin`, `check_frame_size`, `check_frame_start`, `check_ccd_setpoint`, a
  negative `ReadoutMode` or `SubExposureDuration`) before the connection check, then the bounds the Connect read
  (`MaxBinX`/`MaxBinY`, the `ReadoutModes` count), refused while faulted, forwarded and written through. A bin write
  reads both bins and the frame back (an upstream without asymmetric binning sets both), and a bin, `ReadoutMode` or
  `FastReadout` write reads the limits that can follow it (`read_mode_limits()`, issue #3911): the frame, `Gain`,
  `Offset`, `CameraXSize`/`YSize`, `MaxADU`, `MaxBinX`/`Y`, the gain, offset and exposure limits and lists,
  `ElectronsPerADU` and `FullWellCapacity`; the image bounds follow the new sensor size. A `Gain` write reads the last two only. The first read-back with no reply ends
  it: the values not read stay as held, and the write does not fail. **PulseGuide** (direction 0 to 3, a duration of 0 to
  `kDefaultMaxPulseGuideMs`, #2292) writes `IsPulseGuiding` true through, as the Telescope's does; the next poll
  serves the upstream's answer. An `IsPulseGuiding` that is not polled keeps its error. With the upstream's
  `CanPulseGuide` false it is `MethodNotImplemented` after the connection check, with nothing sent (#4022); a
  `CanPulseGuide` that did not read is forwarded.
- **AbortExposure and StopExposure** are forwarded even while the link is faulted (refused only for a lost link) and
  read `CameraState` back. They reach the upstream after an earlier command (the caller order), and they end an image
  download that runs (next bullet), also when the upstream then refuses the command.
- **ImageArray** is fetched in the command path, never polled: refused while faulted, then the client's
  `get_image_array()` with the bounds the Connect computed (`image_fetch_bounds()`): a body cap of the full sensor at
  four bytes an element plus 64 KiB (three planes for a Color sensor or one that did not say), at most 512 MiB and at
  least 1 MiB, and a timeout of 5 s plus the cap at 1 MiB/s, at most 300 s. The image is held until the next
  StartExposure, a Disconnect or a frame that reads `ImageReady` false; until then a read answers it again without a
  call. `ImageArrayVariant` is `NotImplemented` (COM only). The download is a command, so another command sent during
  it waits for it.
- **What ends a download** (`DownloadGate`, issue #3924): a stalled one would hold the command slot for its whole
  timeout. AbortExposure, StopExposure, Disconnect, a Connect that relinks, a lost link and
  `CameraDriver::set_image_downloads_allowed(false)` end it within about a second, and so does a reader that gets the
  slot while a stop still waits for it. The reader gets `NotConnected` when the link went, else `InvalidOperation` (not
  "asked too early": there was an image). An ended download is never a link fault, and the next exposure downloads as
  usual. Nothing else ends one: a slow download that still moves keeps its whole timeout, with no low-speed limit.
  AlpacaHTTP calls `set_image_downloads_allowed(false)` when it removes or replaces a camera (#4170). An `ImageArray`
  request can still hold the old driver. A refused edit restores the camera with downloads still enabled.
  `Server::stop()` also disables downloads before joining its workers. A server start allows them again.
- A refused connection on any command or on the image download is a lost link at once; another call with no reply is
  `DriverException`. Actions and `Command*` are not forwarded.

#### The Dome proxied device (issue #1753 slice 5, #2705)

The same config, self-loop check, Connect (Platform 7 is `IDomeV3`; a version 2 or older upstream gets
`Connected=true`), branded Name, snapshot, poll and link rules as the ObservingConditions device, with the same loss
bound. No Dome member is missing by version: every one the driver calls is in `IDomeV2`.

- **Connect** reads the eight capabilities once (`CanFindHome`, `CanPark`, `CanSetAltitude`, `CanSetAzimuth`,
  `CanSetPark`, `CanSetShutter`, `CanSlave`, `CanSyncAzimuth`), each a value or the upstream's error. They are static
  metadata: they keep answering while the link is faulted, and while disconnected (the last Connect's value, false
  before any).
- **Snapshot.** The frame is `Slewing`, `Azimuth`, `Altitude`, `AtHome`, `AtPark`, `ShutterStatus` and `Slaved`, each a
  value or the upstream's error. The poll asks `Slewing` and each other member unless the Connect read its capability as
  false (`CanSetAzimuth`, `CanSetAltitude`, `CanFindHome`, `CanPark`, `CanSetShutter`, `CanSlave`); a capability that
  answered an error keeps its member polled. A poll makes 1 to 7 calls (7 for a dome with every capability). A member
  the poll skips is asked once at Connect, and that answer (a value, or the upstream's `NotImplemented`) is served
  unchanged. A stale frame is served, never refused (decision 0010 rule 6): each getter answers the last poll's value
  until the loss bound. A latched fault refuses the frame with `DriverException`. `DeviceState` is the dome base's, from
  the same getters, its `TimeStamp` the frame's age (`device_state_age()`).
- **Never settled from the frame.** A dome moves hardware, and the frame can be a poll period old. A command writes only
  its in-progress state through: `SlewToAzimuth`, `SlewToAltitude`, `FindHome` and `Park` write `Slewing` true,
  `OpenShutter` and `CloseShutter` write `Slewing` true and `ShutterStatus` Opening or Closing, whatever the frame says. Only a poll that
  sampled after the command writes `Slewing` false or the shutter Open or Closed. Azimuth, Altitude, AtHome and AtPark
  stay the measured ones until the next poll. A motion or shutter PUT with no usable reply writes its in-progress state
  too before its `DriverException` reaches the caller (the upstream may have acted); an upstream error answer writes
  nothing.
- **AbortSlew** is forwarded even while the link is faulted: the safety stop is refused only for a lost link
  (`NotConnected`). One with no usable reply is sent again (`put_stop()`), three tries of 2 s in all, then raised; an
  upstream error answer or a refused connection is not tried again. It writes nothing: a dome coasts after the stop, so
  `Slewing` (and `Slaved`, which the stop ends) reads the upstream's answer at the next poll. An AbortSlew sent while a
  slew's body runs waits for it (the caller order above), so it reaches the upstream after the slew.
- **The other commands**, each refused while the link is faulted and judged by the upstream (its `NotImplemented` for a
  capability it lacks, its `InvalidValue` for an angle out of range, both unchanged): `SyncToAzimuth` reads the
  upstream's `Azimuth` back and writes it through (a read with no reply leaves it to the next poll and does not fail the
  sync), the `Slaved` write writes `Slaved` through, `SetPark` writes nothing. A NaN or infinite
  angle is `InvalidValue` before the connection check; a finite one goes upstream as given.
- **A link lost mid-slew** never reads `Slewing` false: faulted, the frame is refused (`DriverException`); lost, every
  member is `NotConnected`. The relink's Connect measures a fresh frame before any getter answers, and sends no stop: the
  upstream's own driver runs the motion it was given.
- **Disconnect.** From its start only AbortSlew is still sent (`UpstreamProxy::checked_put()`, above).
  Nothing is stopped at Disconnect: a Dome has no MoveAxis, and the upstream runs each motion it took to its end.
- A refused connection on any command is a lost link at once; another call with no reply is `DriverException`.
  Actions and `Command*` are not forwarded.

#### The CoverCalibrator proxied device (issue #1753 slice 5, #2704)

The same config, self-loop check, Connect (Platform 7 is `ICoverCalibratorV2`; a version 1 upstream gets
`Connected=true`), branded Name, snapshot, poll and link rules as the ObservingConditions device, with the same loss
bound.

- **Connect** reads `CoverState`, `CalibratorState` and `MaxBrightness` once. A `CoverState` or `CalibratorState` of
  `NotPresent` marks that part absent for the connection: its state getter answers `NotPresent` and `CoverMoving` or
  `CalibratorChanging` false (ICoverCalibratorV2), `Brightness` (no calibrator) and the part's commands answer
  `NotImplemented` after the connection check, and none of them is asked of the upstream again. A state answered with an
  error counts as present. `MaxBrightness` is the upstream's value or error, served unchanged. All of it is static: it
  keeps answering while the link is faulted.
- **Members by version.** An `ICoverCalibratorV1` upstream has no `CoverMoving` or `CalibratorChanging`: neither is
  called. This driver is an `ICoverCalibratorV2`, so it answers them from the frame: `CoverMoving` is `CoverState`
  `Moving`, `CalibratorChanging` is `CalibratorState` `NotReady`, and a state of `Error` or the upstream's own error
  throws.
- **Snapshot.** The frame is `CoverState`, `CoverMoving`, `CalibratorState`, `CalibratorChanging` and `Brightness`, each
  a value or the upstream's error (a state number outside the ASCOM enumeration is a `DriverException` answer). A stale
  frame is served, never refused (decision 0010 rule 6): each getter answers the last poll's value until the loss bound.
  While a fault is latched `CoverState` and `CalibratorState` read `Unknown` (the ASCOM word for it, as the WandererAstro
  cover; driver-lifecycle "Cache-backed reads must track link health"), and `CoverMoving`, `CalibratorChanging` and
  `Brightness` throw `DriverException`. `DeviceState` is the base class's, from the same getters.
- **OpenCover and CloseCover** are refused while the link is faulted. The body forwards the command and writes
  `CoverState` `Moving` through, and `CoverMoving` true from a V2 upstream, whatever the frame said: the frame can be a
  poll period old, so only the poll writes the cover settled.
- **CalibratorOn**: a negative brightness is `InvalidValue` before the connection check, one above the `MaxBrightness`
  the Connect read is `InvalidValue` after it (with no `MaxBrightness` value the upstream judges the range, and its
  `InvalidValue` passes through). **CalibratorOn and CalibratorOff** are refused while faulted. The body forwards the
  command and writes `CalibratorState` `NotReady` through, and `CalibratorChanging` true from a V2 upstream; CalibratorOn
  also writes `Brightness` as sent. Only the poll writes the calibrator `Ready` or `Off`.
- **HaltCover** is forwarded even while the link is faulted: the safety stop is refused only for a lost link
  (`NotConnected`). One with no usable reply is sent again (`put_stop()`, decision 0030 rule 2); after the third try it
  throws `DriverException` with the move still reported. Its body writes `CoverMoving` false through and then reads the upstream's `CoverState` and writes it
  through (only the upstream knows where the cover stopped); a read with no usable reply leaves it to the next poll and
  does not fail the Halt. A HaltCover sent while an OpenCover's body runs waits for it (the caller order above).
- A refused connection on any command is a lost link at once; another call with no reply is `DriverException`.
  Actions and `Command*` are not forwarded.

Tests use the loopback `FakeAlpacaServer` (`AlpacaCore/tests/fake_alpaca_server.h`, 127.0.0.1 only, with stall,
drop, HTTP 500, bad JSON and no-ErrorNumber modes) over the real libcurl client, and `FakeHttpClient` where a case
counts calls. The device tests (`test_remotealpaca_observingconditions.cpp`, `test_remotealpaca_safetymonitor.cpp`,
`test_remotealpaca_rotator.cpp`, `test_remotealpaca_filterwheel.cpp`, `test_remotealpaca_switch.cpp`,
`test_remotealpaca_telescope.cpp` (its `[goto-safety]` cases cover the cap, the relink stop
and, with `(#4421)`, a time limit's stop that the upstream only answered),
`test_remotealpaca_focuser.cpp`, `test_remotealpaca_covercalibrator.cpp`, `test_remotealpaca_dome.cpp`, `test_remotealpaca_camera.cpp`, the contract sweep and the `[stress]` cases
in `test_remotealpaca_concurrency_stress.cpp`) answer from `AlpacaUpstreamScript`
(`AlpacaCore/tests/alpaca_upstream_script.h`, a responder for `FakeHttpClient`; `Kind::SafetyMonitor` scripts a
SafetyMonitor upstream, `Kind::Rotator` a Rotator whose moves run until `finish_move()` or a Halt, `Kind::FilterWheel`
a FilterWheel whose Position write reads -1 until `finish_wheel_move()`, `Kind::Switch` a Switch keyed by `Id` whose
asynchronous writes run until `finish_async()` or a CancelAsync, after which `StateChangeComplete` raises
`OperationCancelled` (`set_call_hook()` gives each upstream call a duration on the fake
clock), `Kind::Telescope` a German mount whose slews land at once or, with
`hold_motion(true)`, run until `finish_motion()` or AbortSlew, `Kind::Focuser` a Focuser whose Move runs until
`finish_move()` or a Halt in unit tests and reaches its target on the task clock in the ConformU host, `Kind::CoverCalibrator` a CoverCalibrator whose cover commands run until `finish_cover()` or
a HaltCover and whose calibrator commands run until `finish_calibrator()`, `Kind::Dome` a Dome whose slews run until
`finish_move()` or an AbortSlew and whose shutter moves until `finish_shutter()`, `Kind::Camera` an 8 x 6 camera whose
exposures run until `finish_exposure()` or StopExposure and whose image it serves as ImageBytes) with the poll on
`FakeTaskClock`. The contract sweep's snapshot
rig for the SafetyMonitor states `IsSafe`'s lost answer in `SnapshotRig::lost_answer`.

ConformU against the ASCOM Alpaca Simulators (OmniSim) runs on the rig host. For the Switch run, set `Duration Switch0`
to 0 and add `NumSwitches` = 10 in the simulators' switch profile (without `NumSwitches` they load their defaults), and
restore the profile afterwards: the default 3 s switch misses ConformU's `SetSwitch` target by itself. The simulators'
telescope can hold the rig's real site, so redact its report (`/conformu` step 6b0). The fake rows in
`scripts/conformu_fake_runs.tsv` run the driver over `AlpacaUpstreamScript` through `FakeHttpClient`.
The ObservingConditions and SafetyMonitor factories in `conformu_observingconditions_factories.h` run the
driver's poll on the real task clock. The CoverCalibrator factory in `conformu_covercalibrator_factories.h`
also supplies `util::default_task_clock()` to the upstream's independent cover and calibrator completion
deadlines. These rows record fake evidence.
