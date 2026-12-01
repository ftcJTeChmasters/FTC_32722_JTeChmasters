# BIOBUZZ Field Reference (2026-27)

**All coordinates in centimeters. Origin (0,0) = Field center. +X = Blue wall, +Y = Far wall. Heading: 0° = +X (toward Blue), CCW positive.**

---

## Field Dimensions

| Parameter | Value (inches) | Value (cm) |
|-----------|----------------|------------|
| Field width (Y-axis, inside walls) | 144" | 365.76 cm |
| Field length (X-axis, inside walls) | 144" | 365.76 cm |
| Half field (center to wall) | 72" | 182.88 cm |
| Tile size | 24" × 24" | 60.96 cm × 60.96 cm |
| Perimeter wall height | 11.7" | 29.72 cm |
| Wall buffer (collision) | 6" | 15.24 cm |

**Tile Grid (6×6):**
- Columns A–F run Red→Blue (+X direction)
- Rows 1–6 run Far wall→Audience (+Y direction)
- Center tiles: C3, C4, D3, D4 meet at origin

---

## Game Elements (from official field CAD: ftc-biobuzz-sim field-manifest.json)

### Hive Frame
- **Footprint**: ~125 cm × 125 cm centered at origin
- **Pivot height**: 111.63 cm (43.95")
- **Pivot separation**: 64.8 cm (25.5") apart along X-axis
  - Blue pivot: X = +32.41 cm, Y = 0
  - Red pivot: X = -32.36 cm, Y = 0

| Cell | Position (inches) | Position (cm) | Heading | Notes |
|------|-------------------|---------------|---------|-------|
| **Blue hive cell** (audience side / -Y, blue nectar) | X=+12.76", Y=-9.4" | X=+32.41, Y=-23.88 | 0° | Scoring target for Blue alliance |
| **Red hive cell** (far side / +Y, red nectar) | X=-12.74", Y=+9.4" | X=-32.36, Y=+23.88 | 180° | Scoring target for Red alliance |

### Flowers (4 total, at wall corners, ~4" inset from corners)

| Flower | Wall / Tile Boundary | Position (inches) | Position (cm) | Heading |
|--------|---------------------|-------------------|---------------|---------|
| **Red flower** | Red wall (Tile A3/A4 boundary) | X=-72", Y=+23.2" | X=-182.88, Y=+58.93 | 180° |
| **Blue flower** | Blue wall (Tile F4/F3 boundary) | X=+72", Y=-23.2" | X=+182.88, Y=-58.93 | 0° |
| **Far wall flower** | Far wall (Tile C1/D1 boundary) | X=-23.2", Y=+72" | X=-58.93, Y=+182.88 | 270° |
| **Audience flower** | Audience wall (Tile C6/D6 boundary) | X=+23.2", Y=-72" | X=+58.93, Y=-182.88 | 90° |

### Loading Zones (11" deep × 24" wide, outside field perimeter)

| Zone | Tile | X Range (in) | Center Y (in) | Center (cm) | Heading |
|------|------|--------------|---------------|-------------|---------|
| **Red loading zone** | A5 (row 5) | -72" to -83" | +36" | X=-196.85, Y=+91.44 | 180° |
| **Blue loading zone** | F2 (row 2) | +72" to +83" | -36" | X=+196.85, Y=-91.44 | 0° |

### Gardens (23" × 2", at far wall corners)

| Garden | Tile | Position (inches) | Position (cm) | Heading |
|--------|------|-------------------|---------------|---------|
| **Red garden** | A1 | X=-60", Y=-72" | X=-152.4, Y=-182.88 | 270° |
| **Blue garden** | F6 | X=+60", Y=+72" | X=+152.4, Y=+182.88 | 90° |

### Pollen / Nectar Staging (from CAD)

**Red nectar (8 positions)**: Near Red loading zone (Tile A5 area) and alliance area
**Blue nectar (8 positions)**: Near Blue loading zone (Tile F2 area) and alliance area
**Pollen (40 positions)**: Distributed across flowers and field

---

## Autonomous Start Positions (in loading zones)

### Blue Alliance (Tile F2: Y = -48" to -24", X ≈ +77.5")
| Position | X (in) | Y (in) | X (cm) | Y (cm) | Heading |
|----------|--------|--------|--------|--------|---------|
| **Pos 1** (left edge) | +77.5" | -48" | +196.85 | -121.92 | 0° |
| **Pos 2** (center) | +77.5" | -36" | +196.85 | -91.44 | 0° |
| **Pos 3** (right edge) | +77.5" | -24" | +196.85 | -60.96 | 0° |
| **Unknown** | +77.5" | -36" | +196.85 | -91.44 | 0° |

### Red Alliance (Tile A5: Y = +24" to +48", X ≈ -77.5")
| Position | X (in) | Y (in) | X (cm) | Y (cm) | Heading |
|----------|--------|--------|--------|--------|---------|
| **Pos 1** (left edge) | -77.5" | +24" | -196.85 | +60.96 | 180° |
| **Pos 2** (center) | -77.5" | +36" | -196.85 | +91.44 | 180° |
| **Pos 3** (right edge) | -77.5" | +48" | -196.85 | +121.92 | 180° |
| **Unknown** | -77.5" | +36" | -196.85 | +91.44 | 180° |

---

## Key Waypoints (for AutoLauncher / DriveTrain)

```java
// Field center
FIELD_CENTER = {0, 0, 0}

// Hive cells (scoring)
BLUE_HIVE_CELL = {+32.41, -23.88, 0}      // cm (audience side / -Y)
RED_HIVE_CELL  = {-32.36, +23.88, 180}     // cm (far side / +Y)

// Flowers (at wall corners)
BLUE_FLOWER       = {+182.88, -58.93, 0}    // cm
RED_FLOWER        = {-182.88, +58.93, 180}  // cm
FAR_WALL_FLOWER   = {-58.93,  +182.88, 270} // cm
AUDIENCE_FLOWER   = {+58.93,  -182.88, 90}  // cm

// Gardens
BLUE_GARDEN = {+152.4, +182.88, 90}   // cm (Tile F6)
RED_GARDEN  = {-152.4, -182.88, 270}  // cm (Tile A1)

// Loading zones (centers)
BLUE_LOADING_ZONE = {+196.85, -91.44, 0}   // cm (Tile F2)
RED_LOADING_ZONE  = {-196.85, +91.44, 180} // cm (Tile A5)
```

---

## Obstacle Definitions (for path planning)

| Obstacle | Center (cm) | Radius (cm) |
|----------|-------------|-------------|
| Hive frame | (0, 0) | ~65 |
| Blue garden | (+152.4, +182.88) | 12" (30.48) |
| Red garden | (-152.4, -182.88) | 12" (30.48) |
| Blue flower | (+182.88, -58.93) | 6" (15.24) |
| Red flower | (-182.88, +58.93) | 6" (15.24) |
| Far wall flower | (-58.93, +182.88) | 6" (15.24) |
| Audience flower | (+58.93, -182.88) | 6" (15.24) |

**Robot collision bounds**: 18" square → half-width = 9" = 22.86 cm (+ clearance)

---

## Sample AutoLauncher Waypoint Sequence

### Blue Alliance (stays on X > 0 side, cannot cross center line)
1. **Start** → Tile F2 (Blue loading zone)
2. **Blue hive cell** → Score blue nectar (+32.41, -23.88) [audience side]
3. **Field center** → (0, 0)
4. **Blue flower** → Score pollen (+182.88, -58.93)

### Red Alliance (stays on X < 0 side, cannot cross center line)
1. **Start** → Tile A5 (Red loading zone)
2. **Red hive cell** → Score red nectar (-32.36, +23.88) [far side]
3. **Field center** → (0, 0)
4. **Red flower** → Score pollen (-182.88, +58.93)

---

## Robot Configuration

- **Footprint**: 18" × 18" square (45.72 cm × 45.72 cm)
- **Collision half-width**: 9" = 22.86 cm
- **Max height**: No limit (R104)
- **Starting configuration**: 18" cube (R102)

---

## References

- [FTC 2026-27 Event Field Setup Guide](https://ftc-resources.firstinspires.org/ftc/archive/2027/field/eventfieldguide)
- [BIOBUZZ Field CAD (ftc-biobuzz-sim)](https://github.com/caryden/ftc-biobuzz-sim/blob/main/cad/field-manifest.json)
- [BIOBUZZ Scorer](https://biobuzz-ten.vercel.app/field/)
- `RobotConstants.java` — Authoritative source for all coordinates in code