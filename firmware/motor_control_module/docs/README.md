# Firmware architecture and operation

## Guides

- [Driving](DRIVING.md): receiver mapping, enabling, rearming, diagnostic builds,
  UART settings, feedback requirements, and CAN timeout diagnostics.
- [Battery](BMS.md): decoder contract, protocol assumptions, monitor commands,
  freshness and outstanding hardware verification.
- [Datasheets and manuals](datasheets/README.md): unchanged manufacturer PDFs,
  origins, revision notes, hashes, and relevant sections.

## Module boundaries

```text
SBUS receiver --> manual mixing ----+
                                   +--> application supervision --> motor output --> CAN
NUC USB Serial/JTAG --> autonomous-+             ^
                                                 |
                                    motor feedback / optional BMS status
```

The native USB Serial/JTAG link carries the binary NUC protocol; runtime firmware
logs are suppressed on that shared channel. The layout separates applications, hardware drivers, protocols, control helpers,
public headers, tests and documentation. It does not claim all responsibilities
have already been extracted: the vehicle application still parses NUC packets,
tracks decoded motor feedback, applies battery policy and makes safety decisions.

## Rules for future changes

1. Hardware drivers move bytes/frames; protocol modules interpret them.
2. SBUS is deliberately a combined receiver driver/decoder in `drivers/`.
3. Decoders expose data/freshness; the application decides warnings and stops.
4. Apply motor installation signs and ERPM limits at one output boundary.
5. Each receive queue has one consumer; distribute copied status snapshots.
6. Acknowledge that a queued CAN message is not measured motor execution.
7. Keep standalone monitors independent of the normal motor-control entry point.
8. Change fault behaviour separately from file moves and document/test it.

Potential next steps are a full NUC parser, then a testable drive supervisor
and common internal command units. CubeMars telemetry decoding has now been
extracted into its protocol module in a separate change.
