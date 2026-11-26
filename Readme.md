# Brooks SLA Tango device server

Controls a Brooks SLA pressure/flow controller over an RS485 serial connection.

## Installation

Install into your Tango Python environment:

```sh
python -m pip install .
```

Dependencies include PyTango and pyserial. The server entry point is `BrooksSLA`.

## Configuration

| Device property | Default | Description |
| --- | --- | --- |
| `Port` | Required | Serial port, e.g. `/dev/ttyBrooks`. |
| `ID` | Required | Controller tag/serial number; its last eight characters are used for discovery. The tag must use ASCII characters 32-95. |
| `ReadbackPollPeriod` | `1.0` | Seconds between acquisition cycles. Must be finite and positive. |
| `ReadbackMaxAge` | `5.0` | Maximum age in seconds of any cached reading. Must be finite and greater than `ReadbackPollPeriod`. Allow additional margin for serial communication time. |

Restart the server or run `Init` after changing device properties.

**Startup and `Init` retain the original behavior of setting zero flow and closing
the valve. Do not use `Init` merely to recover a connection if those changes are
unwanted.**

### Cached readings and writes

One background worker acquires `Readback`, both setpoint representations, and
`Valve`. Both setpoints come from one controller transaction. Client reads perform
no serial I/O and return cached values with their original acquisition timestamps.
Cycles never overlap; an overlong cycle is followed by the next cycle immediately.

Until the first complete successful cycle, after a communication failure, or when
a sample exceeds `ReadbackMaxAge`, reads raise an error (`ReadbackUnavailable` for
pressure, `AttributeUnavailable` for other readings). A successful cycle restores
valid reads. Errors are never represented as fabricated measurement values.

Setpoint writes and the `Control`, `Open`, and `Close` commands remain synchronous
and require successful controller acknowledgements. A setpoint acknowledgement
refreshes both cached setpoints. Valve commands invalidate the cached valve state
and request a new acquisition: the physical analog override can differ from the
digital command. Reading `Valve` can briefly report that no measurement is
available until that acquisition completes.

All serial I/O is serialized. Synchronous commands/writes can still delay other
requests while they execute or wait for an acquisition. Writes are **never
automatically replayed**. If an acknowledgement is lost, the controller may
already have applied the write; inspect the recovered measurements before
deciding whether to retry.

### Connection recovery and health

After a communication failure the worker closes the old connection and retries
discovery/acquisition after delays of 1, 2, 4, 8, 16, then at most 30 seconds.
Successful acquisition resets the backoff. Recovery also works after an initial
connection failure. Neither automatic recovery nor the explicit `Reconnect`
command writes a setpoint or changes the valve; startup writes are not replayed.
`Reconnect` performs a synchronous connection attempt and full acquisition and
reports an error if it fails.

On automatic reconnection, unexpected controller unit changes cause a fault
rather than silently changing the meaning of cached readings. After checking the
configuration, run `Reconnect` to accept the new units and refresh attribute
metadata. Client applications that cache attribute configuration may need to
reload it.

Health is available without serial I/O:

- `LastSuccessfulUpdate`: Unix timestamp in seconds of the last complete
  successful acquisition; `0` before any successful cycle.
- `ConsecutiveFailures`: failed communication/reconnection attempts since the last
  successful cycle.
- `State`/`Status`: communication or freshness problems report `FAULT`, initial
  acquisition reports `INIT`, and measured valve state reports `ON` (controlled),
  `OPEN`, `CLOSE`, or `UNKNOWN`. Reading `Valve` no longer changes device state.

The standard Python logger `tangods_brookssla.BrooksSLA` logs the first failure at
ERROR and recovery at INFO, rather than emitting a traceback every polling cycle.
Enable INFO logging to see recovery messages.

Reinitialization and shutdown stop the worker before closing the serial port.
Each frame reception and serial write has a bounded one-second timeout.
Read-only commands may make up to three attempts, so an acquisition or shutdown
can take longer when replies are missing.

### Serial protocol

The driver reads complete frames by their byte count, preserves payload bytes
including `0xFF`, and checks the checksum, response address, command, status, and
expected payload length. Echoed requests and unrelated frames are ignored within
the response deadline. Known read-only commands, including discovery, make up to
three attempts when no valid matching frame arrives. Retries are logged as
warnings and separated by 50 ms. Successful first attempts have no added delay.
Controller-reported errors and serial I/O exceptions are not retried within a
transaction. Writes and unknown commands are always sent only once.

Discovery constructs the address from the reported manufacturer, device type,
and unique identifier, using secondary-master addressing as in the original
driver. Broadcast discovery retains its existing address. Requests end at the
checksum, without an extra converter-padding byte. On the tested FT232R
connection, appending an extra byte caused approximately every other request to
receive no reply; removing it restored consecutive responses. See the
[Brooks SLA RS485 protocol manual](https://www.brooksinstrument.com/hubfs/RS485-Manual-SLA5800-SLAMf-EN.pdf).

Timeout errors include the transmitted (`TX`) and received (`RX`) bytes in hex,
including incomplete or rejected frames. `RX=<none>` means no bytes were received.
These diagnostics also cover discovery failures, before a controller instance is
available. A write timeout still does not establish whether the write was applied.

## Tests

With the package and dependencies installed:

```sh
python -m unittest discover -s tests -v
```

Tests cover serial framing using a simulated serial port and device behavior using
a real PyTango test server with a simulated controller. Physical hardware
validation is still required.
