# Reproducing the ACAV reports

This folder contains the final recorded ACAV runs and the small set of run
summaries required to regenerate the analyses. It includes 105 reportable
RunRecords: 12 for E1, 22 for E2, 66 for E3, and 5 for E6. E1 also includes
the summaries for its 12 expected fail-stop runs, so its full 24-run matrix
can be reported.

These are records from runs on STK 12.6. Re-running the **analysis** below
does not require STK, MATLAB, or ROS. Re-running the simulations does require
the Windows/STK/MATLAB setup described in [installation](../docs/installation.md).
The mock backend is for offline software checks; mock results are deliberately
not reportable and are not the source of the records here.

## Contents

`records/` contains the RunRecords, run configurations, campaign manifests,
and only the log summaries consumed by the report program. Large diagnostic
and application logs are omitted. Absolute local user paths have been removed
from the bundled manifests and summaries. The E2 paired report was regenerated
from the included seed records and matches the archived paired report.

`reports/` contains JSON reports regenerated from these records using the
analysis code in this repository. `SHA256SUMS.txt` lists checksums for the
published files.

The RunRecords identify source code versions `db7cfb65cf201043eb67295c72f649b5743a7eec`
(E1, E3, E6) and `91f36b9d964512fa9c88568fe01bcdf790096005` (E2). The original
run tags were `final-runs-e1-e3-e6` and `final-runs-e2`. Their original-source
references and the limits of this repository's history are documented in
[provenance](provenance.md).

## Run the reports

From the repository root, install the small Python dependencies and expose the
ACAV source package:

```powershell
python -m pip install PyYAML matplotlib
$env:PYTHONPATH = (Resolve-Path .\src\acav).Path + ";" + $env:PYTHONPATH
```

Generate the reports:

```powershell
python -m acav.campaign_cli report --experiment E1 --output-dir reproducibility\records\E1 --repeats 3 --json reproducibility\reports\E1.json
python -m acav.campaign_cli report --experiment E2 --output-dir reproducibility\records\E2\reference --json reproducibility\reports\E2-reference.json

$seedDirs = 2..10 | ForEach-Object { "--include-dir"; "reproducibility\records\E2\seed-$($_.ToString('00'))" }
python -m acav.campaign_cli report --experiment E2 --output-dir reproducibility\records\E2\seed-01 @seedDirs --json reproducibility\reports\E2-paired.json

python -m acav.campaign_cli report --experiment E3 --output-dir reproducibility\records\E3 --repeats 5 --fault-seeds 5 --repeats-lockstep 3 --repeats-rtf05 3 --json reproducibility\reports\E3.json
python -m acav.campaign_cli report --experiment E6 --output-dir reproducibility\records\E6 --repeats 5 --json reproducibility\reports\E6.json
```

The report command writes figures beside each campaign unless `--no-figures`
is supplied. `matplotlib` is needed for figures; omit it and add
`--no-figures` for JSON-only analysis.

## Provenance and limits

Each RunRecord retains its backend, STK and MATLAB versions, scenario digest,
run configuration, and source code version. The runs used STK 12.6.0 and MATLAB
R2023b Update 6. The records support re-analysis of the published experiment;
they do not let a reader rerun STK's HPOP propagation or independently measure
the STK-specific timing results without access to STK.
