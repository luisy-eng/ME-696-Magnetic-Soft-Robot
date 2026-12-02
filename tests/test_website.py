from pathlib import Path
from web3d.server import ROOT, SITE


def test_website_sections():
    page = (SITE / 'index.html').read_text()
    for section in ('design','fabrication','modeling','experiments','comparison'):
        assert f'id="{section}"' in page
    assert 'src="/simulator"' in page
    assert 'Simulation · not experimental footage' in page
    assert 'No validated deformation' in page
    assert 'Add name before publishing' in page


def test_assets_and_templates_exist():
    for rel in ('styles.css','app.js','assets/step4d-motion.mp4',
                'assets/model-prediction.csv','assets/actuator-cad-v02.zip',
                'data/measurements-template.csv'):
        assert (SITE/rel).is_file()


def test_comparison_is_labelled_unvalidated():
    page = (SITE/'index.html').read_text()
    assert 'not a validated prediction' in page
    assert '60 mm / +360° / 8 s' in page


def test_existing_numerical_backend_untouched():
    from web3d.server import calculate
    result = calculate({'study_mode':'flat','n_steps':11})
    assert result['study']=='flat'
    assert len(result['frames'])==11
