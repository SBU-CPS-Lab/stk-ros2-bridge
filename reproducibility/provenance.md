# Run source map

The RunRecords preserve the source commit that was checked out when each
experiment ran:

| Experiments | Recorded source commit | Original run tag |
|---|---|---|
| E1, E3, E6 | `db7cfb65cf201043eb67295c72f649b5743a7eec` | [`final-runs-e1-e3-e6`](https://github.com/mohammadamin-alizadeh/DT-ADCS/tree/final-runs-e1-e3-e6) |
| E2 | `91f36b9d964512fa9c88568fe01bcdf790096005` | [`final-runs-e2`](https://github.com/mohammadamin-alizadeh/DT-ADCS/tree/final-runs-e2) |

The original commits and tags are in the research repository's history. The
tags point to later commits that record the run freeze; each RunRecord's
`provenance.code_version` identifies the exact commit used for that run. The
tagged commits are also browsable directly: [`db7cfb6`](https://github.com/mohammadamin-alizadeh/DT-ADCS/commit/db7cfb65cf201043eb67295c72f649b5743a7eec)
and [`91f36b9`](https://github.com/mohammadamin-alizadeh/DT-ADCS/commit/91f36b9d964512fa9c88568fe01bcdf790096005).

This repository's Git history is a separate copy and does not contain those
commit objects or tag refs. Its analysis program has been used to regenerate
the reports from the archived RunRecords; the E2 paired report matches the
archived report. This demonstrates that the published records can be
re-analysed here. It does not claim that the current source tree is a
bit-for-bit copy of either simulation source commit.

The runs used STK 12.6.0 and MATLAB R2023b Update 6. The public records retain
the per-run scenario digest, configuration, backend, and software versions.
Local absolute paths were removed from the bundled campaign and log summaries.
