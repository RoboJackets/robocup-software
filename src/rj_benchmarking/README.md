Reusable assessment, refactor, and verification template.

| Package Details | Entry |
| --- | --- |
| **Package name** | rj_benchmarking |
| **Assigned owner(s)** | Quinton McDonnell |
| **Reviewer(s)** |  |
| **Date started revision** | 11/1/2026 |

## 1. Package Identity and Tier

Define the package's purpose and fixed architectural classification before work starts.

| Field | Details |
| --- | --- |
| **Plain-language purpose** | Allows the placement of a Timer object at the top of any scope which will record the elapsed time once the scope ends. Every time is recorded in a Registry node which saves the global data and per-robot data to separate CSV files on program end. |
| **Current responsibilities** | Measure scope duration with an RAII Timer. Publishes each measurement as a Latency message (label, robot ID, duration in ns) on the /registry topic. Collects published measurements, grouping them by robot ID and label. A robot ID of -1 indicates a global measurement which has its own grouping. On shutdown, writes one CSV for each robot plus one global CSV. |
| **Out of scope** | Not meant for use in contexts where code won't exit cleanly as CSV is only saved on clean shutdown. |

## 2. Dependency Rules

Map package relationships before adding, deleting, or moving code. Dependency direction should remain downward through the tier stack.

### Dependency Summary

| Field | Details |
| --- | --- |
| **Depends on** | rj_msgs, rj_common |
| **Depended on by** | None |


## 3. Operational Expectations

| Field | Details |
| --- | --- |
| **Failure behavior** | If the Registry node is not stopped cleanly, the CSV files will never be written. |
| **Recovery behavior** | No automatic recovery behavior; if the Registry node is restarted it will not recover previous measurements. |
| **Configuration** | Global measurements are saved using robot ID -1 for the latency message. |

## 4. Testing

### Test Coverage and Runtime Quality

| Field | Details |
| --- | --- |
| **Unit testing** | None |
| **Coverage gaps** | Issues with saving the CSV file like write access. |
| **Observed outliers** | None |