"""Literature baseline for ME 696 Topic 1; not measurements of the provided sheet.

Source: Hu, W. et al., Small-scale soft-bodied robot with multimodal
locomotion, Nature 554, 81–85 (2018), Fig. 1a.
DOI: https://doi.org/10.1038/nature25443
Figure 1a dimensions are 3.7 mm by 1.5 mm by 185 micrometers.
The depicted magnetization profile has phase beta_R = 45 degrees.
The model's profile-angle convention must NOT be assumed equivalent
without checking the original supplementary definition.
"""
HU_2018_LENGTH_M = 3.7e-3
HU_2018_WIDTH_M = 1.5e-3
HU_2018_THICKNESS_M = 185e-6
HU_2018_FIG1A_PROFILE_PHASE_DEG = 45.0
HU_2018_SOURCE = "Hu et al. (2018), Nature 554, Fig. 1a, doi:10.1038/nature25443"


def parameter_provenance(params):
    """Return reference provenance, without claiming supplied sample was measured."""
    thickness = float(params.get('thickness_mm', 0.185))
    model_phase = float(params.get('phase_deg', 0.0))
    return {
        'sheet_length_mm': {'value': HU_2018_LENGTH_M*1000, 'basis': HU_2018_SOURCE, 'status': 'published reference geometry'},
        'sheet_width_mm': {'value': HU_2018_WIDTH_M*1000, 'basis': HU_2018_SOURCE, 'status': 'published reference geometry'},
        'sheet_thickness_mm': {
            'value': thickness,
            'reference_value': HU_2018_THICKNESS_M*1000,
            'basis': HU_2018_SOURCE,
            'status': 'published default (not measured sample)' if abs(thickness - HU_2018_THICKNESS_M*1000) < 1e-8 else 'user sensitivity-study override',
        },
        'magnetization_phase_deg': {
            'model_value': model_phase,
            'paper_figure_example_beta_R_deg': HU_2018_FIG1A_PROFILE_PHASE_DEG,
            'basis': HU_2018_SOURCE,
            'status': 'model phase parameter: not asserted equivalent to paper beta_R',
        },
        'modulus_kpa': {'value': float(params.get('modulus_kpa',100)), 'status': 'uncalibrated model assumption'},
        'magnetization_ka_m': {'value': float(params.get('magnetization_ka_m',60)), 'status': 'uncalibrated model assumption'},
        'density_kg_m3': {'value': 1500.0, 'status': 'uncalibrated Step 4D model assumption'},
        'cube_side_mm': {'value': 19.05, 'status': 'course-provided nominal magnet specification'},
        'cube_br_t': {'value': float(params.get('br_t',1.43)), 'status': 'N52-grade nominal remanence assumption, not measured'},
    }
