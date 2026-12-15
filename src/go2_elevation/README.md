# go2_elevation

Terrain slope from lidar elevation surveys as a prior in Nav2's global costmap, so the
planner avoids steep ground before the robot has seen it.

| Site | Survey | Cell | Area |
|------|--------|------|------|
| `corvallis` | Oregon state lidar (DOGAMI), 2023 in town | 3 ft (0.91 m) | city, Bald Hill, McDonald-Dunn forest |
| `mdrs` (URC) | USGS / State of Utah 2018, rest from 2020 and 2022 | 0.5 m around MDRS (2 km north, about 8 km other ways), then 1 m | MDRS, Factory Butte, Hanksville |
| `drumheller` (CIRC) | NRCan HRDEM mosaic, rest MRDEM | 1 m; 30 m on farmland in the corners, which hides small cliffs | Horsethief Canyon and Nacmine to Rosedale, Wayne, East Coulee |

Other areas: add them to `config/sites.yaml`. Everything is bare earth: buildings, trees
and anything built since the survey are not in it.

**Water looks like flat, easy ground.** Only the banks of a river show up as steep. Don't
send routes across water and expect the prior to object.

## Use

Once, on the laptop, with internet (6 GB in `~/.ros/go2_elevation/`, plus 2 GB while it runs; about 20 minutes):

```bash
sudo apt install python3-rasterio python3-pyproj
ros2 run go2_elevation fetch_dem.py          # or: fetch_dem.py mdrs
```

For the 3D map, and the web map without internet, also prepare these maps (laptop only,
another 8 GB, about 20 minutes; see [below](#maps-without-internet)). If an older version of
the script made your maps, delete the `osm.json` files first to get the building heights:

```bash
ros2 run go2_elevation fetch_map.py
```

Build `go2_elevation` and `go2_nav` on the Jetson and copy the slopes there (2.4 GB; the
robot needs only these two files per site):

```bash
# Laptop
rsync -av --mkpath --progress --prune-empty-dirs --include='*/' --include=slope.npy \
      --include=site.json --exclude='*' \
      ~/.ros/go2_elevation/ northjar@192.168.123.99:.ros/go2_elevation/
```

Then everything runs on the robot:

```bash
# Jetson
ros2 launch go2_nav navigation.launch.py with_gps:=true use_elevation_prior:=true
```

The prior appears once the map is aligned with GPS, after about 5 m of driving with RTK.
Until then, and wherever there is no survey, Nav2 works as before.

## How it works

```
GPS fixes + TF map → gps → georef_node.py → /georef ──┐
survey (slope.npy) ───────────────────────────────────┼→ elevation_prior_node.py
TF map → base_link ───────────────────────────────────┘        ↓
                            ElevationLayer (global costmap) ← /elevation_prior (60 m window)
```

- Cost rises from 0 at `free_slope` (10°) to just below lethal at `steep_slope` (30°).
  From `lethal_slope` (35°) up the planner never goes there. All are launch arguments.
- The live layers keep priority: the higher cost wins, so the prior never clears an
  obstacle. Unseen ground gets at least `unknown_cost`, so seen ground is preferred.
- It only affects the global plan, not MPPI's local costmap, and slope costs the same
  uphill, downhill and sideways.

## Accuracy

The surveys are in NAD83. `fetch_dem.py` moves them about 1.5 m onto WGS84, which is what
GPS gives here. What is left is the RTK base: it surveys itself in, so its position, and
with it every fix, can be off by a metre or two, differently after each survey-in.
`position_margin` (1 m) widens steep ground to allow for that. If the slopes visibly sit
beside the real ones, shift them while running:

```bash
ros2 param set /elevation_prior offset_east 1.5
```

A base at a known WGS84 position would remove this error.

## Maps without internet

`go2_map_ui.py` draws three things from this data, on the laptop: the **Slope** layer, a
**Terrain** map (shaded relief with OpenStreetMap roads, buildings and water) and stored
satellite images. When the online maps don't load, the page switches to them by itself.

Its **3D** view uses the survey's heights on the same grid (`height.npy`). Building outlines
are OpenStreetMap's. Their height is the median of roof minus ground in the same surveys'
surface model, for about 9 of 10 buildings in Corvallis and Drumheller; the rest, and all at
MDRS, where no surface model is set up, are drawn 4 m high in another colour. Roofs are drawn
flat, and trees are left out.

Satellite images are stored for Corvallis and MDRS only (USGS, about 2 m per pixel). There is
no source for Drumheller that allows bulk download at a useful resolution, so without internet
it shows the terrain map there.
