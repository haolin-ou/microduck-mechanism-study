# Historical inspection attempts

This collection preserves 51 original inspection records, logs and helper scripts from the plush-shell integration, shell-fit and shell-inspection directories. It complements the full baseline/proportional/wrapped reports and component-fit records, rather than replacing their failures with a new success claim. Source entries, hashes and path cleanups are recorded in `manifest.json`. Identical prepared contents share one file; original entry mappings remain explicit.

Private project prefixes were removed from text/logs, and absolute JSON path values were reduced to basenames. JSON numbers, booleans, nulls, keys and list structure remain unchanged. Six reports' crossing-pair totals were independently recounted from their saved per-pose pair records; all match the stored summaries. `summary-audit.json` preserves those recounts. These are historical sample records, not new geometry calculations or continuous-motion guarantees.

`shell-inspection/tests-installed.log` retains a failed historical test run: the shell preset file was missing, with one error and 21 skipped tests. `failure-lines.json` indexes the relevant text. It is distinct from later successful synthetic geometry regression runs. No failure has been removed or claimed fixed by this recovery.

The stored `installed-smoke.json` labels the checker workflow as passed while retaining 90 crossing pairs. A functioning inspection interface is not the same as collision-free geometry. Likewise, the comparison report's reference and proportional snapshots use different pose counts; they are not a controlled like-for-like benchmark. Stored pose arrays and snapshot metadata do not include the full generated robot geometry or missing NPZ archives needed to replay these checks.

Historical helper scripts retain their original dependency assumptions, including `D:/Microduck` and the installed editor environment. They were syntax-checked but not executed. Path-cleaned metadata is evidence, not a portable runtime configuration. Original source files and logs remain untouched in the local archive.

Run `python verify.py` with Python 3.11 to verify all prepared hashes, parse archived Python and recount the report totals. No hardware, policy, physics, GUI or Blender process is launched.

The `assembly/` subfolder additionally preserves three original GUI launch helpers and two historical verification summaries. The helpers require the original installed editor and preset layout; they were syntax-checked, not launched. Summary success fields refer only to their historical checks, not a current end-to-end GUI or hardware test.
