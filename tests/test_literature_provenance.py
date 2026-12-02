"""Provenance regression; does not run expensive simulation."""
from simulator.models.literature_reference import (
    HU_2018_LENGTH_M, HU_2018_WIDTH_M, HU_2018_THICKNESS_M,
    parameter_provenance,
)
from simulator.models.n52_inertial import Parameters
from web3d.server import DEFAULTS, read_parameters

def test_published_reference_defaults():
    p=Parameters()
    assert abs(p.length_m - HU_2018_LENGTH_M) < 1e-15
    assert abs(p.width_m - HU_2018_WIDTH_M) < 1e-15
    assert abs(p.thickness_m - HU_2018_THICKNESS_M) < 1e-15
    assert abs(DEFAULTS['thickness_mm'] - 0.185) < 1e-10

def test_phase_vs_reference_is_explicit():
    p=parameter_provenance(DEFAULTS)
    assert p['magnetization_phase_deg']['paper_figure_example_beta_R_deg']==45
    assert p['magnetization_phase_deg']['model_value']==0
    assert 'not asserted equivalent' in p['magnetization_phase_deg']['status']

def test_changed_thickness_not_claimed_published():
    p=parameter_provenance(read_parameters({'thickness_mm':0.2}))
    assert p['sheet_thickness_mm']['value']==0.2
    assert p['sheet_thickness_mm']['status']=='user sensitivity-study override'

def test_classify_material_params_as_assumptions():
    p=parameter_provenance(DEFAULTS)
    assert 'assumption' in p['modulus_kpa']['status']
    assert 'assumption' in p['magnetization_ka_m']['status']
