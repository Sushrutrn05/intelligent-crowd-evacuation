# Stage 2 multi-room demonstration

This directory records a Sequential run of the new building simulation on
`buildings/three_room.building` with `configs/building_three_room.cfg`.

Reproduce from the repository root:

```powershell
cmake --build build-all --config Release
.\build-all\Release\pcap_building_sequential.exe `
  buildings\three_room.building `
  configs\building_three_room.cfg `
  results\stage2_demo\three_room
```

The run uses 40 pedestrians: 20 spawned in `west`, 10 in `spine`, and 10 in
`east`. Exits are `main` (from `east`) and `service` (from `spine`). Doors
`west_door` and `east_door` are open.

## Outputs

| File | Contents |
| --- | --- |
| `three_room_geometry.csv` | normalized rooms, walls, doors, exits, spawns, obstacle |
| `three_room_connectivity.csv` | door-to-room and exit-to-room resolution, components, exit reachability |
| `three_room_snapshots.csv` | per-agent state, room id, route index, target exit |
| `three_room_summary.csv` | per-step active/exited totals and per-room occupancy |
| `three_room_run.csv` | run metadata and wall-clock total |
| `demo_check.csv` | assertions derived from the run |
| `three_room_trajectories.svg` | trajectory map colored by starting room |

## Recorded result

- 40/40 pedestrians exited.
- Run stopped after 860 steps (17.2 simulated seconds) because the building was empty.
- Initial occupancy: `west` 20, `spine` 10, `east` 10.
- Routes: 20 `west -> spine -> service`, 10 `spine -> service`, 10 `east -> main`.
- 0 active snapshots outside the assigned room rectangle.
- All 20 `west -> spine` crossings occurred inside the door span at `x = 10`,
  `y = 4..6` (sampled y range 4.489 to 5.537).
