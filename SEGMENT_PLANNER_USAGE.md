# Segment-Based Route Planner

## Overview

The segment-based route planner generates optimal trail routes for a specific segment area without the expensive precomputation of all Dijkstra paths. This dramatically reduces computation time from days to seconds.

## How It Works

Instead of precomputing shortest paths from every node in the entire trail network (which can take 10+ days), this planner:

1. **Local Graph Construction**: Builds a graph only for segments within a specified radius of your target segment
2. **On-Demand Dijkstra**: Computes shortest paths only as needed for the local area
3. **Greedy Route Building**: Constructs an efficient route that includes your target segment and nearby trails
4. **Time-Bounded Planning**: Ensures the route fits within your specified time limit

## Usage

### Basic Command

```bash
python3 plan_segment_route_standalone.py <segment_id> [options]
```

### Examples

#### 1. Plan a 4-hour route around segment 700:
```bash
python3 plan_segment_route_standalone.py 700 --time 4h --output-json route.json
```

#### 2. Plan a 2-hour route with custom pace:
```bash
python3 plan_segment_route_standalone.py 750 --time 2h --pace 12 --output-json route.json
```

#### 3. Plan with larger search radius and GPX output:
```bash
python3 plan_segment_route_standalone.py 800 --time 3h --search-radius 8 --output-gpx route.gpx
```

#### 4. Specify custom starting point:
```bash
python3 plan_segment_route_standalone.py 700 --time 4h --start-lat 43.6719 --start-lon -116.2293
```

### Options

- `segment_id`: The ID of the target segment to include in the route (required)
- `--segments`: Path to trail segments JSON file (default: `data/traildata/trail.json`)
- `--time`: Maximum time for the route (e.g., '4h', '3.5h', '240m') (default: 4h)
- `--pace`: Pace in minutes per mile (default: 10.0)
- `--grade`: Grade factor for elevation adjustment (default: 0.0)
- `--road-pace`: Pace on roads in minutes per mile (default: 12.0)
- `--max-foot-road`: Maximum miles of road walking allowed (default: 3.0)
- `--search-radius`: Search radius in miles around the target segment (default: 5.0)
- `--start-lat`: Starting latitude (optional, defaults to target segment start)
- `--start-lon`: Starting longitude (optional, defaults to target segment start)
- `--output-gpx`: Path to output GPX file (optional)
- `--output-json`: Path to output JSON file with route details (optional)
- `--verbose`: Enable verbose logging

## Performance Comparison

### Traditional Approach (Full Dijkstra Precomputation)
- **Time**: 10+ days for full trail network
- **Memory**: Requires large cache storage (GB+)
- **CPU**: Intensive parallel processing required

### Segment-Based Approach
- **Time**: 1-5 seconds per route
- **Memory**: Minimal (only local graph)
- **CPU**: Single-threaded, lightweight

## Output Format

### JSON Output
The JSON output includes:
- Target segment ID and name
- Route statistics (distance, elevation, time)
- List of all trail segments in the route

### GPX Output
Standard GPX track format compatible with:
- GPS devices
- Mapping applications (Google Earth, etc.)
- Trail tracking apps

## Tips for Best Results

1. **Search Radius**: Start with 3-5 miles for good local coverage. Increase for longer routes.

2. **Time Budget**: Allow 10-20% buffer in your time estimate for real-world conditions.

3. **Pace Settings**: 
   - Fast hiking: 8-10 min/mile
   - Normal hiking: 10-12 min/mile
   - Leisurely: 12-15 min/mile

4. **Grade Factor**: Use 0.1-0.3 for elevation adjustment (adds time for uphill sections)

## Troubleshooting

### "No path found to target segment"
- Try increasing the search radius
- Check if the segment ID is correct
- Verify the segment exists in your data file

### "No more segments can be added within time limit"
- Decrease your time budget
- Reduce the search radius
- Adjust your pace settings

### "Could not find return path to start"
- This is normal for linear routes
- Consider specifying a different starting point
- Increase search radius to include more connecting trails

## Integration with Existing System

This planner can be integrated into the main challenge planner as an alternative to full precomputation:

```python
from plan_segment_route_standalone import plan_segment_route, SegmentRouteConfig

# Configure for a specific segment
config = SegmentRouteConfig(
    segment_id="700",
    max_time_hours=4.0,
    pace=10.0,
    search_radius_mi=5.0
)

# Generate route
route = plan_segment_route(target_segment, nearby_segments, config)
```

## Future Enhancements

Potential improvements to consider:
- Multi-segment targeting (plan route including multiple specific segments)
- Elevation-aware routing (prefer flatter or hillier routes)
- Trail condition integration (avoid muddy/closed trails)
- Multi-day planning with segment-based approach
- Caching of local graphs for frequently accessed areas