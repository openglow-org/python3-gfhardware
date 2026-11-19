Python modules for accessing and controlling Glowforge brand CNC laser hardware.

`forgefirm-app/` contains the ForgeFIRM Glowforge web-service applications
built on these modules: `gfhome.py` (one-shot service-driven homing),
`gfcloud.py` (full cloud-mode controller daemon, with init script), and
`ffmachine.py` (the shared hardware-machine glue both use). They are not part
of the `gfhardware` Python package; the ForgeFIRM image recipes install them
directly from this directory. Cloud mode is documented on the documentation
site: https://docs.forgefirm.org/technical/forgefirm/cloud-mode/

## Install

From a git checkout only: the `gfutilities` release on PyPI lags the
library this code imports, so `pip install gfhardware` does not give a
working pair. `setup.py` requires `gfutilities`, which pip takes from PyPI
unless a `Glowforge-Utilities` checkout is installed first
(`pip install -e ../Glowforge-Utilities`). The ForgeFIRM image builds both
from their git pins.

## Test

Each module runs in its own interpreter, as CI runs them, with a
`Glowforge-Utilities` checkout beside this repository:

```sh
(set -e; for t in tests/test_*.py; do python3 -m unittest -v "tests.$(basename "$t" .py)"; done)
```

## Contributing

[AGENTS.md](AGENTS.md) carries the rules for this repository and for the
project: safety ordering, proof before done, the push order, and the writing
rules. They apply to human contributors too.

## License

`gfhardware` and the ForgeFIRM applications are MIT licensed (see `LICENSE`),
with one third-party component under a different license:

- `gfhardware/src/bayer.c` and `bayer.h` are the Bayer demosaicing routines
  from libdc1394 (Damien Douxchamps, Frederic Devernay; VNG and AHD from Dave
  Coffin's DCRAW), licensed **LGPL-2.1-or-later** (`LICENSE.LGPL-2.1`). They
  are compiled into the `gfhardware._cam` extension module together with the
  MIT sources. Because this repository carries the complete source of both
  parts and the standard build (`setup.py`), anyone can modify the LGPL
  component and rebuild or relink `_cam` against it, which is how the LGPL's
  relinking requirement is met.

Binary packages built from this repository (including the ForgeFIRM image
recipes) declare `MIT & LGPL-2.1-or-later` accordingly.

---

Glowforge is a trademark of Glowforge, Inc. This project is not affiliated
with, authorized by, or endorsed by Glowforge, Inc.
