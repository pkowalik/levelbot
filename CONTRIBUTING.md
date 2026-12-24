# Contributing

The most useful thing right now is a **built robot and a real floor**.

- **Built one:** open an issue with photos, your `floor.html`, and straightedge readings at a few high and low spots.
- **Something doesn't fit:** open an issue with the part name, your printer and a photo.
- **Code:** run the tests first.

```bash
pip install "./software[dev]"
cd software
python -m pytest
```

- **Changed a part:** include both the STEP and STL files, and check that it still prints on a 210 × 210 mm bed.
