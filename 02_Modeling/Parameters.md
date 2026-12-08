# Model Parameters and Provenance

## Reference model

The active model uses literature-based material reference values,
geometry derived from apparatus measurements, and nominal magnet
properties. Values are NOT independently calibrated for the actual strip.

| Parameter | Value | Source / status |
|---|---:|---|
| Strip length L | 3.7 mm | Hu et al. (2018), reference geometry |
| Strip width w | 1.5 mm | Hu et al. (2018), reference geometry |
| Strip thickness t | 0.185 mm | Hu et al. (2018), reference geometry |
| Young's modulus E | 84,500 Pa | Hu et al., Supplementary Information, reference material |
| E reported uncertainty | +/- 2,500 Pa | Published reference uncertainty |
| Magnetization M | 62,000 A/m | Hu et al., Supplementary Information, reference material |
| M reported uncertainty | +/- 10,000 A/m | Published reference uncertainty |
| Initial magnetization phase | pi/4 rad (45 deg) | Paper-derived reference; coordinate convention needs verification |
| Magnet cube side | 19.05 mm | Nominal 3/4-inch cube |
| Magnet remanence Br | 1.42 T | Nominal N52 estimate; not field-calibrated |
| Magnet center z | -41.02 mm | Geometry-derived nominal estimate |
| Magnet horizontal position | 1.85 mm | Assumed model parameter |
| Magnet orientation | 90 deg | Assumed orientation |
| Uniform reference field | 5 mT at 225 deg | Illustrative baseline |
| Numerical segments | Varies by test | 10, 14, 18, 24, 32 in mesh study |

## Apparatus geometry

Reference plane: upper surface of the circular specimen dish, z = 0.

- Magnet-center to large acrylic underside: 34.73 mm, operator-identified reference.
- Large acrylic plate thickness: 5.37 mm, measured.
- Dish floor thickness: 0.92 mm, assumed equal to measured rim thickness.
- Nominal magnet-center-to-strip distance: 41.02 mm.
- The dish is assumed to sit flush against the large acrylic plate.

Calculation:

    34.73 + 5.37 + 0.92 = 41.02 mm

The physical measurement endpoints, dish-floor assumption,
magnet orientation, and positioning uncertainty should be stated
when interpreting this distance.

## Physics parameters

Bending stiffness for a rectangular section:

    EI = E*w*t^3/12

Segment length:

    ds = L/N

Local reference magnetization direction:

    beta(s) = 2*pi*s/L + beta0

Magnetic energy:

    U_mag = - integral( M_vector dot B_vector ) dV

The model uses a point-dipole approximation for the N52 magnet.
Its accuracy relative to the actual 19.05 mm cube has not been verified.

## Interpretation

The published E and M are reference values for the authors'
material, not measured properties of our individual specimen.

The 41.02 mm geometry is a nominal estimate, not a calibrated
magnetic field measurement.

The calculated horizontal offset is a quasi-static equilibrium
coordinate, NOT a measured or predicted rolling distance.

## Source

W. Hu, G. Z. Lum, M. Mastrangeli, M. Sitti,
"Small-scale soft-bodied robot with multimodal locomotion,"
Nature 554, 81-85 (2018).
DOI: 10.1038/nature25443.
See article Supplementary Information for material properties.
