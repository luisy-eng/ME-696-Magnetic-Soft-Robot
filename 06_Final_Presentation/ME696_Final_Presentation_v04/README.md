# ME696 final presentation v04 — Field Notes

Editable widescreen PowerPoint and PDF backup. 15 main slides (including Q&A/resources) and 3 technical backup slides. Speaker notes give a roughly 9:55 main-talk plan including the website demonstration, leaving about 2 minutes for Q&A under the 12-minute limit.

## Actual media (recommended before presenting)

From the repository root:

    python3 -m pip install python-pptx Pillow
    python3 06_Final_Presentation/ME696_Final_Presentation_v04/add_evidence.py

The script writes a separate `_with_evidence.pptx` file and preserves the original. It looks for the real stage photo, CAD assembly and original full-body solver figure in the website assets or the project workspace. If they are not found, the existing labeled diagrams/plots remain. Review slides 3 and 10 after running. The PDF backup represents the original deck, not the media-enriched copy. To export the enriched deck, use PowerPoint's PDF export.

## Presentation

Use presenter view for the speaker notes. Slide 13 links to the public website; prepare the reference case beforehand. Keep the local website or PDF available in case the network is slow. Slide 15 contains the public URL, GitHub and source paper. Slides 16–18 are technical backups. The deck states that the obstacle crossing is numerical, not experimental. Public custom solver runs remain disabled unless the deployment is separately changed.
