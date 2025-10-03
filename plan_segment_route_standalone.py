#!/usr/bin/env python3
"""
Standalone segment-based route planner that generates optimal routes for a single segment area
without precomputing all Dijkstra paths.
"""

import argparse
import json
import logging
import os
import sys
from dataclasses import dataclass
from typing import Dict, List, Optional, Set, Tuple, NamedTuple

import networkx as nx
from tqdm import tqdm

logger = logging.getLogger(__name__)


class Edge(NamedTuple):
    """Represents a trail or road segment edge."""
    seg_id: str
    name: str
    start: Tuple[float, float]  # (lon, lat)
    end: Tuple[float, float]    # (lon, lat)
    length_mi: float
    elev_gain_ft: float
    coords: List[Tuple[float, float]]
    kind: str = "trail"  # "trail" or "road"
    direction: str = "both"  # "both", "ascent", or "descent"
    access_from: Optional[str] = None


@dataclass
class SegmentRouteConfig:
    """Configuration for segment-based route planning."""
    segment_id: str
    max_time_hours: float = 4.0
    start_point: Optional[Tuple[float, float]] = None
    pace: float = 10.0  # minutes per mile
    grade: float = 0.0
    road_pace: float = 12.0
    max_foot_road: float = 3.0
    road_threshold: float = 0.25
    search_radius_mi: float = 5.0  # Limit search to nearby segments
    output_gpx: Optional[str] = None


def load_segments(path: str) -> List[Edge]:
    """Load trail segments from JSON file."""
    with open(path) as f:
        data = json.load(f)
    
    segments = []
    
    # Handle different JSON formats
    if 'segments' in data:
        seg_list = data['segments']
    elif 'features' in data:
        seg_list = data['features']
    elif 'trailSegments' in data:
        seg_list = data['trailSegments']
    else:
        seg_list = data if isinstance(data, list) else []
    
    for item in seg_list:
        # Extract properties based on format
        if 'properties' in item:
            props = item['properties']
            geom = item.get('geometry', {})
            coords = geom.get('coordinates', [])
        else:
            props = item
            coords = item.get('coordinates', item.get('coords', []))
        
        # Get segment ID
        seg_id = (props.get('id') or props.get('seg_id') or 
                 props.get('segId') or props.get('SegmentId', ''))
        
        # Get segment name
        name = (props.get('name') or props.get('seg_name') or 
               props.get('segName') or props.get('SegmentName', ''))
        
        # Get direction
        direction = props.get('direction', props.get('Direction', 'both'))
        
        # Calculate length and endpoints
        if coords and len(coords) >= 2:
            start = tuple(coords[0][:2])  # (lon, lat)
            end = tuple(coords[-1][:2])   # (lon, lat)
            
            # Calculate length
            length_mi = 0.0
            for i in range(len(coords) - 1):
                length_mi += haversine_distance(
                    coords[i][1], coords[i][0],
                    coords[i+1][1], coords[i+1][0]
                )
            
            # Get elevation gain
            elev_gain_ft = props.get('elev_gain_ft', props.get('elevation_gain', 0.0))
            
            segments.append(Edge(
                seg_id=str(seg_id),
                name=name,
                start=start,
                end=end,
                length_mi=length_mi,
                elev_gain_ft=elev_gain_ft,
                coords=coords,
                kind="trail",
                direction=direction,
                access_from=None
            ))
    
    return segments


def estimate_time(edge: Edge, pace: float, grade: float, road_pace: float) -> float:
    """Estimate time in minutes to traverse an edge."""
    base_pace = road_pace if edge.kind == "road" else pace
    
    # Add elevation factor
    if edge.length_mi > 0:
        grade_factor = (edge.elev_gain_ft / (edge.length_mi * 5280)) * grade
    else:
        grade_factor = 0
    
    adjusted_pace = base_pace * (1 + grade_factor)
    return edge.length_mi * adjusted_pace


def haversine_distance(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Calculate the great circle distance between two points in miles."""
    from math import radians, cos, sin, asin, sqrt
    
    # Convert to radians
    lat1, lon1, lat2, lon2 = map(radians, [lat1, lon1, lat2, lon2])
    
    # Haversine formula
    dlat = lat2 - lat1
    dlon = lon2 - lon1
    a = sin(dlat/2)**2 + cos(lat1) * cos(lat2) * sin(dlon/2)**2
    c = 2 * asin(sqrt(a))
    
    # Radius of earth in miles
    r = 3956
    return c * r


def find_segments_in_area(
    target_segment: Edge,
    all_segments: List[Edge],
    radius_mi: float
) -> List[Edge]:
    """Find all segments within a given radius of the target segment."""
    # Get the center point of the target segment
    center_lat = (target_segment.start[1] + target_segment.end[1]) / 2
    center_lon = (target_segment.start[0] + target_segment.end[0]) / 2
    
    nearby_segments = []
    for seg in all_segments:
        # Check if either endpoint is within radius
        seg_lat = (seg.start[1] + seg.end[1]) / 2
        seg_lon = (seg.start[0] + seg.end[0]) / 2
        
        dist = haversine_distance(center_lat, center_lon, seg_lat, seg_lon)
        if dist <= radius_mi:
            nearby_segments.append(seg)
    
    logger.info(f"Found {len(nearby_segments)} segments within {radius_mi} miles of segment {target_segment.seg_id}")
    return nearby_segments


def build_local_graph(
    segments: List[Edge],
    pace: float,
    grade: float,
    road_pace: float
) -> nx.DiGraph:
    """Build a NetworkX graph from a list of segments."""
    G = nx.DiGraph()
    
    for e in segments:
        w = estimate_time(e, pace, grade, road_pace)
        G.add_edge(e.start, e.end, weight=w, edge=e)
        
        # Add reverse edge for bidirectional segments
        if e.direction == "both":
            rev = Edge(
                e.seg_id,
                e.name,
                e.end,
                e.start,
                e.length_mi,
                e.elev_gain_ft,
                list(reversed(e.coords)),
                e.kind,
                e.direction,
                e.access_from,
            )
            G.add_edge(e.end, e.start, weight=w, edge=rev)
    
    return G


def edges_from_path(G: nx.DiGraph, path: List[Tuple[float, float]]) -> List[Edge]:
    """Convert a path of nodes to a list of edges."""
    edges = []
    for i in range(len(path) - 1):
        edge_data = G.get_edge_data(path[i], path[i + 1])
        if edge_data and 'edge' in edge_data:
            edges.append(edge_data['edge'])
    return edges


def write_gpx(path: str, edges: List[Edge], name: str = "Route") -> None:
    """Write a list of edges to a GPX file."""
    import gpxpy
    import gpxpy.gpx
    
    gpx = gpxpy.gpx.GPX()
    track = gpxpy.gpx.GPXTrack(name=name)
    gpx.tracks.append(track)
    
    segment = gpxpy.gpx.GPXTrackSegment()
    track.segments.append(segment)
    
    for edge in edges:
        for coord in edge.coords:
            point = gpxpy.gpx.GPXTrackPoint(latitude=coord[1], longitude=coord[0])
            segment.points.append(point)
    
    with open(path, 'w') as f:
        f.write(gpx.to_xml())


def find_connected_segments(
    G: nx.DiGraph,
    start_node: Tuple[float, float],
    max_time_minutes: float
) -> Dict[Tuple[float, float], float]:
    """
    Find all nodes reachable from start_node within max_time using Dijkstra.
    Returns a dictionary of {node: time_from_start}.
    """
    # Use single-source Dijkstra with cutoff
    lengths = nx.single_source_dijkstra_path_length(
        G, start_node, cutoff=max_time_minutes, weight="weight"
    )
    return lengths


def plan_segment_route(
    target_segment: Edge,
    nearby_segments: List[Edge],
    config: SegmentRouteConfig
) -> List[Edge]:
    """
    Plan an optimal route that includes the target segment and nearby segments.
    Uses local Dijkstra computation instead of precomputed paths.
    """
    # Build local graph
    G = build_local_graph(nearby_segments, config.pace, config.grade, config.road_pace)
    logger.info(f"Built graph with {G.number_of_nodes()} nodes and {G.number_of_edges()} edges")
    
    # Determine starting point
    if config.start_point:
        # Find nearest node to the specified start point
        nodes = list(G.nodes())
        start_node = min(nodes, key=lambda n: 
            (n[0] - config.start_point[0])**2 + (n[1] - config.start_point[1])**2)
    else:
        # Use the start of the target segment
        start_node = target_segment.start
    
    max_time_minutes = config.max_time_hours * 60
    
    # Find reachable segments using local Dijkstra
    logger.info(f"Computing reachable nodes from {start_node} within {config.max_time_hours} hours...")
    reachable = find_connected_segments(G, start_node, max_time_minutes)
    logger.info(f"Found {len(reachable)} reachable nodes")
    
    # Filter to get unique trail segments that are reachable
    reachable_segments = []
    seen_ids = set()
    
    for seg in nearby_segments:
        if seg.seg_id in seen_ids:
            continue
        # Check if either endpoint is reachable
        if seg.start in reachable or seg.end in reachable:
            reachable_segments.append(seg)
            seen_ids.add(seg.seg_id)
    
    # Ensure target segment is included
    if target_segment.seg_id not in seen_ids:
        reachable_segments.append(target_segment)
    
    logger.info(f"Planning route with {len(reachable_segments)} reachable segments")
    
    # Use a greedy approach to build the route
    route = []
    visited_segments = set()
    current_pos = start_node
    remaining_time = max_time_minutes
    
    # First, ensure we visit the target segment
    try:
        # Find path to target segment start
        path_to_target = nx.shortest_path(G, current_pos, target_segment.start, weight="weight")
        path_edges = edges_from_path(G, path_to_target)
        
        path_time = sum(estimate_time(e, config.pace, config.grade, config.road_pace) 
                       for e in path_edges)
        
        if path_time < remaining_time:
            route.extend(path_edges)
            route.append(target_segment)
            current_pos = target_segment.end
            remaining_time -= path_time + estimate_time(
                target_segment, config.pace, config.grade, config.road_pace)
            visited_segments.add(target_segment.seg_id)
            logger.info(f"Added target segment {target_segment.seg_id}, remaining time: {remaining_time:.1f} min")
    except nx.NetworkXNoPath:
        logger.warning(f"No path found to target segment {target_segment.seg_id}")
        # Try starting from target segment instead
        current_pos = target_segment.start
        route.append(target_segment)
        remaining_time -= estimate_time(
            target_segment, config.pace, config.grade, config.road_pace)
        visited_segments.add(target_segment.seg_id)
    
    # Greedily add more segments while time allows
    iteration = 0
    max_iterations = 20  # Prevent infinite loops
    
    while remaining_time > 30 and len(visited_segments) < len(reachable_segments) and iteration < max_iterations:
        iteration += 1
        best_segment = None
        best_path = None
        best_score = float('inf')
        
        for seg in reachable_segments:
            if seg.seg_id in visited_segments:
                continue
            
            # Try to find path to this segment
            for endpoint in [seg.start, seg.end]:
                try:
                    path = nx.shortest_path(G, current_pos, endpoint, weight="weight")
                    path_edges = edges_from_path(G, path)
                    
                    # Calculate time for path + segment
                    path_time = sum(estimate_time(e, config.pace, config.grade, config.road_pace) 
                                  for e in path_edges)
                    seg_time = estimate_time(seg, config.pace, config.grade, config.road_pace)
                    total_time = path_time + seg_time
                    
                    # Check if we can return to start after this segment
                    return_endpoint = seg.end if endpoint == seg.start else seg.start
                    try:
                        return_path = nx.shortest_path(G, return_endpoint, start_node, weight="weight")
                        return_edges = edges_from_path(G, return_path)
                        return_time = sum(estimate_time(e, config.pace, config.grade, config.road_pace) 
                                        for e in return_edges)
                        
                        if total_time + return_time <= remaining_time:
                            # Score based on efficiency (new trail per time)
                            score = total_time / seg.length_mi if seg.length_mi > 0 else float('inf')
                            if score < best_score:
                                best_score = score
                                best_segment = seg
                                best_path = (path_edges, endpoint == seg.end)
                    except nx.NetworkXNoPath:
                        continue
                    
                except nx.NetworkXNoPath:
                    continue
        
        if best_segment is None:
            logger.info("No more segments can be added within time limit")
            break
        
        # Add the best segment to the route
        path_edges, needs_reverse = best_path
        route.extend(path_edges)
        
        if needs_reverse and best_segment.direction == "both":
            # Add reversed segment
            rev = Edge(
                best_segment.seg_id,
                best_segment.name,
                best_segment.end,
                best_segment.start,
                best_segment.length_mi,
                best_segment.elev_gain_ft,
                list(reversed(best_segment.coords)),
                best_segment.kind,
                best_segment.direction,
                best_segment.access_from,
            )
            route.append(rev)
            current_pos = best_segment.start
        else:
            route.append(best_segment)
            current_pos = best_segment.end
        
        visited_segments.add(best_segment.seg_id)
        
        # Update remaining time
        seg_time = estimate_time(best_segment, config.pace, config.grade, config.road_pace)
        path_time = sum(estimate_time(e, config.pace, config.grade, config.road_pace) 
                       for e in path_edges)
        remaining_time -= (seg_time + path_time)
        
        logger.info(f"Added segment {best_segment.seg_id} ({best_segment.name}), "
                   f"remaining time: {remaining_time:.1f} min")
    
    # Return to start if not already there
    if current_pos != start_node:
        try:
            return_path = nx.shortest_path(G, current_pos, start_node, weight="weight")
            return_edges = edges_from_path(G, return_path)
            route.extend(return_edges)
            logger.info("Added return path to start")
        except nx.NetworkXNoPath:
            logger.warning("Could not find return path to start")
    
    return route


def main(argv=None):
    """Main entry point for segment-based route planning."""
    parser = argparse.ArgumentParser(
        description="Generate optimal route for a single segment area without full Dijkstra precomputation"
    )
    
    parser.add_argument(
        "segment_id",
        help="ID of the target segment to include in the route"
    )
    
    parser.add_argument(
        "--segments",
        default="data/traildata/trail.json",
        help="Path to trail segments JSON file"
    )
    
    parser.add_argument(
        "--time",
        type=str,
        default="4h",
        help="Maximum time for the route (e.g., '4h', '3.5h', '240m')"
    )
    
    parser.add_argument(
        "--pace",
        type=float,
        default=10.0,
        help="Pace in minutes per mile"
    )
    
    parser.add_argument(
        "--grade",
        type=float,
        default=0.0,
        help="Grade factor for elevation"
    )
    
    parser.add_argument(
        "--road-pace",
        type=float,
        default=12.0,
        help="Pace on roads in minutes per mile"
    )
    
    parser.add_argument(
        "--max-foot-road",
        type=float,
        default=3.0,
        help="Maximum miles of road walking allowed"
    )
    
    parser.add_argument(
        "--search-radius",
        type=float,
        default=5.0,
        help="Search radius in miles around the target segment"
    )
    
    parser.add_argument(
        "--start-lat",
        type=float,
        help="Starting latitude (default: target segment start)"
    )
    
    parser.add_argument(
        "--start-lon",
        type=float,
        help="Starting longitude (default: target segment start)"
    )
    
    parser.add_argument(
        "--output-gpx",
        help="Path to output GPX file"
    )
    
    parser.add_argument(
        "--output-json",
        help="Path to output JSON file with route details"
    )
    
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="Enable verbose logging"
    )
    
    args = parser.parse_args(argv)
    
    # Setup logging
    log_level = logging.DEBUG if args.verbose else logging.INFO
    logging.basicConfig(
        level=log_level,
        format='%(asctime)s - %(name)s - %(levelname)s - %(message)s'
    )
    
    # Parse time argument
    time_str = args.time.lower()
    if time_str.endswith('h'):
        max_time_hours = float(time_str[:-1])
    elif time_str.endswith('m'):
        max_time_hours = float(time_str[:-1]) / 60
    else:
        max_time_hours = float(time_str)
    
    # Load segments
    logger.info(f"Loading segments from {args.segments}")
    segments = load_segments(args.segments)
    logger.info(f"Loaded {len(segments)} segments")
    
    # Find target segment
    target_segment = None
    for seg in segments:
        if seg.seg_id == args.segment_id:
            target_segment = seg
            break
    
    if target_segment is None:
        logger.error(f"Segment {args.segment_id} not found in {args.segments}")
        logger.info(f"Available segment IDs (first 20): {[seg.seg_id for seg in segments[:20]]}")
        return 1
    
    logger.info(f"Target segment: {target_segment.name} ({target_segment.seg_id})")
    logger.info(f"  Length: {target_segment.length_mi:.2f} mi")
    logger.info(f"  Elevation gain: {target_segment.elev_gain_ft:.0f} ft")
    
    # Find nearby segments
    nearby_segments = find_segments_in_area(
        target_segment, segments, args.search_radius
    )
    
    # Create configuration
    start_point = None
    if args.start_lat is not None and args.start_lon is not None:
        start_point = (args.start_lon, args.start_lat)
    
    config = SegmentRouteConfig(
        segment_id=args.segment_id,
        max_time_hours=max_time_hours,
        start_point=start_point,
        pace=args.pace,
        grade=args.grade,
        road_pace=args.road_pace,
        max_foot_road=args.max_foot_road,
        search_radius_mi=args.search_radius,
        output_gpx=args.output_gpx
    )
    
    # Plan the route
    logger.info("Planning route...")
    route = plan_segment_route(target_segment, nearby_segments, config)
    
    if not route:
        logger.error("Failed to generate a route")
        return 1
    
    # Calculate route statistics
    total_distance = sum(e.length_mi for e in route)
    total_elevation = sum(e.elev_gain_ft for e in route)
    total_time = sum(estimate_time(e, config.pace, config.grade, config.road_pace) 
                    for e in route)
    
    # Count unique trail segments
    unique_segments = set()
    for e in route:
        if e.kind == "trail":
            unique_segments.add(e.seg_id)
    
    logger.info(f"\nRoute Statistics:")
    logger.info(f"  Total distance: {total_distance:.2f} mi")
    logger.info(f"  Total elevation gain: {total_elevation:.0f} ft")
    logger.info(f"  Estimated time: {total_time:.0f} min ({total_time/60:.1f} hours)")
    logger.info(f"  Unique trail segments: {len(unique_segments)}")
    logger.info(f"  Target segment included: {args.segment_id in unique_segments}")
    
    # Write GPX file if requested
    if args.output_gpx:
        logger.info(f"Writing GPX file to {args.output_gpx}")
        os.makedirs(os.path.dirname(args.output_gpx) or ".", exist_ok=True)
        write_gpx(args.output_gpx, route)
    
    # Write JSON file if requested
    if args.output_json:
        logger.info(f"Writing JSON file to {args.output_json}")
        os.makedirs(os.path.dirname(args.output_json) or ".", exist_ok=True)
        
        route_data = {
            "segment_id": args.segment_id,
            "segment_name": target_segment.name,
            "statistics": {
                "total_distance_mi": round(total_distance, 2),
                "total_elevation_ft": round(total_elevation, 0),
                "estimated_time_min": round(total_time, 0),
                "estimated_time_hours": round(total_time / 60, 1),
                "unique_segments": len(unique_segments)
            },
            "segments": [
                {
                    "seg_id": e.seg_id,
                    "name": e.name,
                    "length_mi": round(e.length_mi, 2),
                    "elevation_ft": round(e.elev_gain_ft, 0),
                    "kind": e.kind
                }
                for e in route if e.kind == "trail"
            ]
        }
        
        with open(args.output_json, 'w') as f:
            json.dump(route_data, f, indent=2)
    
    logger.info("Route planning complete!")
    return 0


if __name__ == "__main__":
    sys.exit(main())