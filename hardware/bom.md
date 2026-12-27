# Printed Trio arm cost estimate

Budget **$1,029 USD** for one follower with cameras and the proposed gravity
spring retrofit, or **$939** without the retrofit. The [Trio assembly](trio.md#main-arm-fit-assembly)
uses six wrist and hand servos, the [ribbed TPU hand](ribbed.md) and parked
forearm roll. The balance springs are disengaged in the current model.

**HOLD fabrication and powered use.** This planning estimate excludes the
leader, computer, printer, tools, labor, shipping and taxes. The motor price
is the builder's figure. Other prices are estimates unless sourced below.
Line totals round to whole dollars, including filament consumed.

| Component | Quantity and price | Estimated USD |
|---|---:|---:|
| GIM8108-8 driverless motors | 3 × $93 | $279 |
| XDrive Mini controllers | 3 × $45 | $135 |
| MT6701 encoder modules | 3 × $4 | $12 |
| **Primary motors, drivers and encoders** | | **$426** |
| STS3215 servos | 6 × $20 | $120 |
| Servo bus interface | 1 × $12 | $12 |
| Tendon sensing components | 6 × $5 | $30 |
| **Wrist and hand** | | **$162** |
| 1.5″ aluminum tubes | 2 × $12 | $24 |
| PETG including supports and waste | 1.5 kg × $18/kg | $27 |
| TPU | 150 g at $30/kg | $5 |
| Bearings, shafts and spacers | Allowance | $35 |
| Screws, nuts, washers and pins | Allowance | $25 |
| UHMWPE line, guides and housings | Allowance | $20 |
| Adhesives and consumables | Allowance | $10 |
| **Structure and transmissions** | | **$146** |
| 24 V 350 W supply | 1 × $35 | $35 |
| 12 V servo supply or converter | 1 × $20 | $20 |
| Microcontroller and communication interfaces | Allowance | $20 |
| Wiring, connectors and distribution | Allowance | $30 |
| **Power and electronics** | | **$105** |
| UVC cameras | 2 × $20 | $40 |
| MaixSense A010 depth camera | 1 × $50 | $50 |
| Camera mounts and cables | Allowance | $10 |
| **Vision** | | **$100** |

## Proposed gravity spring retrofit

The [Split balance mechanism](split.md#fixed-gravity-springs) uses two lift
springs and one forearm spring. Two packs leave one spare. The
[project catalog](../src/robot/arm/mcmaster-extension.tsv) lists $18.15 per pair.
The extra hardware below assumes a similar layout on Trio. Mounting geometry,
preload and loads still need validation for the printed shoulder and elbow.

| Additional component | Quantity | Estimated USD |
|---|---:|---:|
| [McMaster 5667N15](https://www.mcmaster.com/5667N15/) extension springs | 2 packs | $36.30 |
| Routing sheaves | 3 | $9 |
| Sheave bearings | 6 | $6 |
| Follower and driver wheels | 2 | $4 |
| Follower bearing and shaft hardware | 1 set | $8 |
| Spring posts, anchors, pins and retainers | 1 set | $10 |
| Additional UHMWPE line | Allowance | $4 |
| Printed supports and mounting ribs | Allowance | $5 |
| Adjustment hardware and incidentals | Allowance | $8 |
| **Proposed gravity spring retrofit** | Rounded | **$90** |
