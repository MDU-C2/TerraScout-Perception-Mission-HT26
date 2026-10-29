# Manufacturer datasheets and protocol references

These PDFs are unchanged third-party reference documents. Copyright remains
with GREPOW/Tattu and CubeMars; they are not project-authored specifications.
Retrieval/copy verification date: 2026-10-29. Manufacturer downloads may change;
SHA-256 values below identify the exact copies included in this commit.

## Tattu Plus 1.0, TAA22K12SP25A

### Specification sheet with CAN appendix

[tattu-taa22k12sp25a-specification-and-can-protocol.pdf](tattu-taa22k12sp25a-specification-and-can-protocol.pdf)

- Provenance: the specification PDF supplied by Vilma earlier in the project.
  No original download URL was retained; do not invent one.
- Cover: GREPOW Specification Approval Sheet, DOC NO. 001, revision E,
  2021-03-15; pack description GRPA495183-25C-44.4V 22000mAh.
- Contains 36 physical PDF pages despite repeated/internal labels ending at
  27. Use PDF page numbers when navigating.
- PDF pages 28-30: CAN framing, message type, source ID and transfer fields.
- PDF pages 30-32: 12S data layout and measurement units.
- PDF pages 34-35: error-bit definitions (table spans pages).
- PDF pages 35-36: CRC reference algorithm.

This is the important protocol reference for `BmsInterface`. The selected
battery firmware/protocol mode must still be matched against real traffic.
In particular, the current incrementing-per-frame option follows the prior
decoder implementation; verify transfer-ID behaviour and exact CRC coverage
rather than assuming the appendix validates every implementation choice.

### Short battery user manual

[tattu-plus-1.0-user-manual.pdf](tattu-plus-1.0-user-manual.pdf)

- Source: https://www.genstattu.com/content/TAA22K12SP25A.pdf
- Two-page manufacturer manual, including pack variants, connector diagrams,
  indicators, operating information and battery handling guidance.
- Useful for identifying the 12S 22 Ah battery and CAN contacts.
- This short manual does not define the decoder byte layout. Use the longer
  specification's CAN appendix for that purpose.

Related official support: https://genstattu.com/support-page/

## CubeMars AK10-9 V3.0 KV60

### Motor datasheet

[cubemars-ak10-9-v3-kv60-datasheet.pdf](cubemars-ak10-9-v3-kv60-datasheet.pdf)

- Source: https://img.cubemars.com/products/cubemars-product-parameter/AK10-9-V3.0-KV60.pdf
- One-page manufacturer motor specification, mechanical drawing and operating
  graph. Match the exact model/revision to the installed hardware.
- Reference for the configured pole-pair count and gearbox ratio. Mechanical
  output RPM must not be confused with electrical motor RPM in CAN commands.

Product page: https://www.cubemars.com/product/ak10-9-v3-0-kv60-robotic-actuator.html

### Driver software and communication manual

[cubemars-v3-driver-software-manual.pdf](cubemars-v3-driver-software-manual.pdf)

- Source: https://www.cubemars.com/data/cms/202610/ak-series-motor-module-v3-driver-software-user-manual-en.pdf
- Cover: V3 Drive Software User Manual, V1.0.1; 47 PDF pages.
- PDF pages 23 onward: driver communication protocols and servo control modes.
- PDF pages 24-26: command IDs, payload encoding and speed-loop example.
- PDF pages 35 and 45: feedback description / CAN command examples; review
  the complete surrounding section when checking fields and scaling.
- Match servo/MIT mode and installed firmware before applying a message layout.
  A datasheet speed rating is not a vehicle operating-speed recommendation.

Official download index: https://www.cubemars.com/technical-support-and-software-download.html

## Implementation verification

The PDFs are references, not proof that a hardware test passed. Battery CRC,
sequence, flags and values still need capture comparison with the battery app.
Motor direction, feedback scaling, speed and stopping need physical checks.
Do not change a wire format while doing a folder-only cleanup.

## File integrity

| File | PDF pages | SHA-256 |
|---|---:|---|
| [cubemars-ak10-9-v3-kv60-datasheet.pdf](cubemars-ak10-9-v3-kv60-datasheet.pdf) | 1 | `3edb44f1faebbfc0e250063f752b6b5d9e2d00be62b56517a1342f49720bbba3` |
| [cubemars-v3-driver-software-manual.pdf](cubemars-v3-driver-software-manual.pdf) | 47 | `c54e3ec9d6e5967b9a93141e8710bb3cb3e192e443a7b4c50c06178acfa3a567` |
| [tattu-plus-1.0-user-manual.pdf](tattu-plus-1.0-user-manual.pdf) | 2 | `18e7c138198a0e20fbfcd60109939322226d906aaf66707c62fe9fe9ddab8823` |
| [tattu-taa22k12sp25a-specification-and-can-protocol.pdf](tattu-taa22k12sp25a-specification-and-can-protocol.pdf) | 36 | `a5edb50afd5cd8e10db637b9937a5d5d9c2352dcf550727d6cf603e2d5f306f3` |
