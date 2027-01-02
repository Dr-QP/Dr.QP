---
type: finding
description: Plastic servo horns are at or over their strength even at a quarter of the stall torque, and 316L stainless steel is the cheapest printed metal that holds at full stall.
stale_after: 2027-07-01
sources:
- id: horn
  resource: cad/servo_horn.py
- id: quotes
  resource: https://www.pcbway.com/rapid-prototyping/manufacture/
- id: pcbway-316l
  resource: https://www.pcbway.com/rapid-prototyping/3d-printing/metal/Stainless-steel/Stainless-steel-316L/
- id: pcbway-tool-steel
  resource: https://www.pcbway.com/rapid-prototyping/3d-printing/metal/Tool-steel/Tool-steel/
- id: pcbway-titanium
  resource: https://www.pcbway.com/rapid-prototyping/3d-printing/metal/Titanium/Titanium-TC4/
- id: pcbway-aluminum
  resource: https://www.pcbway.com/rapid-prototyping/3d-printing/metal/aluminum/Aluminum-0/
- id: eos-316l
  resource: https://www.eos.info/05-datasheet-images/Assets_MDS_Metal/EOS_StainlessSteel_316l/material_datasheet_eos_stainlesssteel_316l_en_web.pdf
- id: eos-ms1
  resource: https://uk.eos.info/03_system-related-assets/material-related-contents/metal-materials-and-examples/metal-material-datasheet/werkzeugstahl_ms1_cx/ms1/ms-ms1-m280_m290_400w_material_data_sheet_07-22_en.pdf
- id: eos-ti64
  resource: https://uk.eos.info/03_system-related-assets/material-related-contents/metal-materials-and-examples/metal-material-datasheet/titan/ti64/material_datasheet_eos_titanium_ti64_m300-4_core_en_web.pdf
- id: nikon-alsi10mg
  resource: https://nikon-slm-solutions.com/wp-content/uploads/2025/11/mds5123.pdf
- id: basf-pa66
  resource: https://download.basf.com/p1/8a8082587fd4b608017fd64108ab6d3b/en/ULTRAMID_A3K_Product_Data_Sheet_Asia_PacificEurope_English.pdf
- id: flashforge-pc-cf
  resource: https://enterprise.flashforge.com/products/pc-cf
---

# Strength and cost of materials for the servo horn

More than half of the original horns, probably of nylon, cracked at a corner of
the socket. The servos ran at full torque. Printed horns of annealed PC-CF, used
with the torque limited to 25 %, broke as well.

## Measurement

### Load

These are calculated values, not measured ones. The stall torque is 25 kg·cm,
the shaft is a nominal 4 mm square, and it is 3.3 mm deep in the socket of
`cad/servo_horn.py`. The fit is snug: with play, the load on the walls is
higher.

| Torque | Pressure on the socket walls | Mean tension at a corner of the hub |
| ------ | ---------------------------- | ----------------------------------- |
| 25 %   | 83 MPa                       | 49 MPa                              |
| 50 %   | 167 MPa                      | 98 MPa                              |
| 100 %  | 333 MPa                      | 197 MPa                             |

The stress in a sharp corner is higher than the mean.

### Strength

The green line is the pressure on the walls at 25 % of the torque, and the red
line is the pressure at full stall. The bar of a material has to be above the
line.

```mermaid
---
config:
  xyChart:
    width: 900
    height: 400
  themeVariables:
    xyChart:
      plotColorPalette: "#4a7fb5, #2e8b57, #c0392b"
---
xychart-beta
    title "Strength and load, MPa"
    x-axis ["PC-CF: 40", "Wet nylon: 50", "Dry nylon: 85", "Aluminum: 230", "316L: 450", "Tool steel: 930", "Titanium: 1147"]
    y-axis "MPa" 0 --> 1200
    bar [40, 50, 85, 230, 450, 930, 1147]
    line [83, 83, 83, 83, 83, 83, 83]
    line [333, 333, 333, 333, 333, 333, 333]
```

The margin is the yield strength divided by the pressure on the walls. Below 1,
the socket deforms or breaks.

| Material             | Yield, MPa | Tensile, MPa | Margin at 25 % | at 50 % | at 100 % |
| -------------------- | ---------- | ------------ | -------------- | ------- | -------- |
| Nylon PA66, dry      | 85         |              | 1.0            | 0.5     | 0.3      |
| Nylon PA66, humid    | 50         |              | 0.6            | 0.3     | 0.2      |
| PC-CF                |            | 40           | 0.5            | 0.2     | 0.1      |
| Aluminum AlSi10Mg    | 230        | 330          | 2.8            | 1.4     | 0.7      |
| Stainless steel 316L | 450        | 560          | 5.4            | 2.7     | 1.4      |
| Tool steel           | 930        | 1,090        | 11             | 5.6     | 2.8      |
| Titanium TC4         | 1,147      | 600          | 14             | 6.9     | 3.4      |

- The tensile strength of the metals is from PCBWay, which gives no yield
  strength. The yield strength is from makers of printers, for parts as printed,
  in the weaker direction.
- PCBWay does not name its tool steel. The yield strength is that of the
  maraging steel MS1, which is an assumption.
- For titanium, the two sources disagree. With 600 MPa, the margin at 100 % is
  1.8 at most.
- The nylon is an unfilled grade for injection molding. The material of the
  original horns is not known.
- The margin of PC-CF uses its tensile strength. The value is for one brand.

### Cost

```mermaid
---
config:
  xyChart:
    width: 900
    height: 400
  themeVariables:
    xyChart:
      plotColorPalette: "#b5793a"
---
xychart-beta
    title "Price of 25 horns, US dollars"
    x-axis ["Aluminum: 115", "316L: 115", "Tool steel: 230", "Titanium: 230", "CNC 7075-T6: 467"]
    y-axis "US dollars" 0 --> 500
    bar [115, 115, 230, 230, 467]
```

Instant estimates from PCBWay in US dollars, without tax, customs, threads and
work by hand. DHL to the US adds 26.55.

| Process and material         | 2 pieces | 25 pieces | Each, of 25 |
| ---------------------------- | -------- | --------- | ----------- |
| Printed aluminum AlSi10Mg    | 19.91    | about 115 | 4.6         |
| Printed stainless steel 316L | 19.91    | 115.29    | 4.61        |
| Printed tool steel           | 37.34    | 230.18    | 9.21        |
| Printed titanium TC4         | 37.34    | about 230 | 9.2         |
| CNC-machined 7075-T6         | 67.54    | 467.16    | 18.69       |

## Closing

Two horns of 316L settle the strength, in a test against a blocked leg at the
torque limit of 25 %: no crack, and no wider socket. The finding closes when the
full set has walked with the same result. If the sockets wear, tool steel is
next.
