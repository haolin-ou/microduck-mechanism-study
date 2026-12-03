# Historical editor deployment and layout records

Eleven original records (one Python layout helper and ten JSON files) are preserved with source/prepared hashes in `manifest.json`. Original project prefixes in JSON path/command values were replaced with `<original-project>`; numeric and boolean fields remain unchanged. The helper was parsed but not executed, and no GUI or hardware was started.

The archived summaries report 49, 52 or 70 tests in particular historical environments and include statements about reviews or fixed findings. These are **claims retained from the original summaries**, not independently rerun test results or a fresh code review. The current reproducible 25-test subset described in the repository README is separate and must not be replaced by these larger counts.

`deployment-hash-comparison.json` compares the four deployment maps against the currently preserved `model_editor/` source. The apply-all, Feetech, grasp and overall-servo snapshots have respectively 2/4, 4/7, 12/15 and 1/11 matching files. Every named file exists, but some belong to different revisions. A successful old summary therefore cannot be transferred wholesale to the current source revision. This comparison does not reconstruct Git history or prove personal authorship.

Layout dimensions and render-standard-deviation values describe historical UI observations, not usability testing or physics. Stored process IDs are historical numbers and not evidence that a process is currently running. Screenshots referenced by basename are available in the repository's existing `gallery/`, rather than duplicated here.

Run `python audit.py` from this directory using Python 3.11. It checks prepared hashes and syntax and repeats the deployment-map comparison against the repository's `model_editor/`. During isolated staging, `--source-root` points at the already published checkout. It does not execute the original layout helper, test suite, robot or deployment commands.
