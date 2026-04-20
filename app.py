import math
import requests

import pandas as pd
import streamlit as st

st.set_page_config(layout="wide", page_title="EV Routing Dashboard")

def compute_distance_matrix(locations):
    """
    Create a distance matrix.
    Attempts to use OSRM for real-world road network distance.
    Falls back to a simple Euclidean distance if the API request fails.
    """
    # Using OSRM API for real-world road distance
    try:
        coord_strings = [f"{loc[0]},{loc[1]}" for loc in locations]
        coords_joined = ";".join(coord_strings)
        url = f"http://router.project-osrm.org/table/v1/driving/{coords_joined}?annotations=distance"
        
        response = requests.get(url, timeout=10)
        response.raise_for_status()
        data = response.json()
        
        if data.get("code") == "Ok" and "distances" in data:
            osrm_matrix = data["distances"]
            matrix = []
            
            # Convert distances from meters to kilometers
            for i, row in enumerate(osrm_matrix):
                new_row = []
                for j, dist in enumerate(row):
                    if i == j:
                        new_row.append(0)
                    else:
                        if dist is None:
                            # Fallback segment
                            raw_distance = math.hypot(
                                locations[i][0] - locations[j][0],
                                locations[i][1] - locations[j][1],
                            ) * 111
                            km_dist = max(1, int(round(raw_distance)))
                        else:
                            km_dist = max(1, int(round(dist / 1000.0)))
                        new_row.append(km_dist)
                matrix.append(new_row)
            return matrix
            
    except Exception:
        # Fallback to Euclidean if anything fails
        pass

    # Fallback: Simple Euclidean distance matrix
    matrix = []
    for from_node in locations:
        row = []
        for to_node in locations:
            if from_node == to_node:
                distance = 0
            else:
                # Multiply by 111 to approximate degrees to kilometers
                # Do NOT allow distance to default to 0 if a route exists
                raw_distance = math.hypot(
                    from_node[0] - to_node[0],
                    from_node[1] - to_node[1],
                ) * 111
                distance = max(1, int(round(raw_distance)))
            row.append(distance)
        matrix.append(row)

    return matrix


def solve_basic_routing(
    distance_matrix,
    demands,
    num_vehicles,
    vehicle_capacity,
    df,
    pywrapcp,
    routing_enums_pb2,
):
    """Solve a basic multi-vehicle routing problem with capacity constraints."""
    depot = 0

    # Create the routing manager and model.
    manager = pywrapcp.RoutingIndexManager(
        len(distance_matrix),
        num_vehicles,
        depot,
    )
    routing = pywrapcp.RoutingModel(manager)

    # Use travel distance as the optimization cost.
    def distance_callback(from_index, to_index):
        from_node = manager.IndexToNode(from_index)
        to_node = manager.IndexToNode(to_index)
        return distance_matrix[from_node][to_node]

    transit_callback_index = routing.RegisterTransitCallback(distance_callback)
    routing.SetArcCostEvaluatorOfAllVehicles(transit_callback_index)

    # Use the demand column to keep each vehicle within its capacity limit.
    def demand_callback(from_index):
        from_node = manager.IndexToNode(from_index)
        return demands[from_node]

    demand_callback_index = routing.RegisterUnaryTransitCallback(demand_callback)
    routing.AddDimensionWithVehicleCapacity(
        demand_callback_index,
        0,
        [vehicle_capacity] * num_vehicles,
        True,
        "Capacity",
    )

    # Use a simple first solution strategy to keep the app fast.
    search_parameters = pywrapcp.DefaultRoutingSearchParameters()
    search_parameters.first_solution_strategy = (
        routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    )

    solution = routing.SolveWithParameters(search_parameters)

    if not solution:
        return None

    vehicle_results = []

    for vehicle_id in range(num_vehicles):
        index = routing.Start(vehicle_id)
        route = []
        route_distance = 0
        route_demand = 0

        while not routing.IsEnd(index):
            node_index = manager.IndexToNode(index)
            location_id = int(df.iloc[node_index]["location_id"])
            demand = int(df.iloc[node_index]["demand"])
            route.append(location_id)
            route_demand += demand

            previous_index = index
            index = solution.Value(routing.NextVar(index))
            route_distance += routing.GetArcCostForVehicle(
                previous_index,
                index,
                vehicle_id,
            )

        end_node_index = manager.IndexToNode(index)
        end_location_id = int(df.iloc[end_node_index]["location_id"])
        route.append(end_location_id)

        vehicle_results.append(
            {
                "vehicle_id": vehicle_id + 1,
                "route": route,
                "distance": route_distance,
                "demand": route_demand,
            }
        )

    return vehicle_results


def format_route(route):
    """Convert a route list into a readable string."""
    return " -> ".join(map(str, route))


def get_battery_status(route_distance, battery_range):
    """Return a clear battery feasibility message for one vehicle."""
    if route_distance <= battery_range:
        remaining_range = battery_range - route_distance
        return f"Within battery range (remaining {remaining_range} km)"

    excess_distance = route_distance - battery_range
    return f"Exceeds battery range by {excess_distance} km"


def get_used_vehicle_results(vehicle_results):
    """Hide vehicles that are not used in the solution."""
    used_vehicle_results = []

    for vehicle in vehicle_results:
        route = vehicle["route"]
        route_is_unused = len(route) == 2 and route[0] == 0 and route[1] == 0

        if route_is_unused or vehicle["demand"] == 0:
            continue

        used_vehicle_results.append(vehicle)

    return used_vehicle_results


def add_vehicle_metrics(vehicle_results, cost_per_km, battery_range):
    """Add cost and battery details to each used vehicle."""
    vehicle_details = []

    for vehicle in get_used_vehicle_results(vehicle_results):
        distance = vehicle["distance"]
        effective_cost_per_km = cost_per_km if cost_per_km > 0 else 1.0
        
        vehicle_details.append(
            {
                "vehicle_id": vehicle["vehicle_id"],
                "route": vehicle["route"],
                "distance": distance,
                "demand": vehicle["demand"],
                "cost": distance * effective_cost_per_km,
                "battery_status": get_battery_status(
                    distance,
                    battery_range,
                ),
            }
        )

    return vehicle_details


def get_total_distance(vehicle_results):
    """Return the total distance across used vehicles."""
    return sum(vehicle["distance"] for vehicle in get_used_vehicle_results(vehicle_results))


def get_total_cost(vehicle_results, cost_per_km):
    """Return the total cost across used vehicles."""
    total_distance = get_total_distance(vehicle_results)
    effective_cost_per_km = cost_per_km if cost_per_km > 0 else 1.0
    return total_distance * effective_cost_per_km


def get_longest_used_route(vehicle_results):
    """Return the longest route among vehicles that serve demand."""
    used_vehicle_results = get_used_vehicle_results(vehicle_results)

    if not used_vehicle_results:
        return 0

    return max(vehicle["distance"] for vehicle in used_vehicle_results)


def is_battery_feasible(vehicle_results, battery_range):
    """Return True when every used route fits within the battery range."""
    return get_longest_used_route(vehicle_results) <= battery_range


def get_feasibility_label(is_feasible):
    """Return a short label for the feasibility summary."""
    if is_feasible:
        return "Feasible under recommended battery range"

    return "Not feasible under current battery range"


def build_configuration_result(
    vehicle_results,
    num_vehicles,
    vehicle_capacity,
    cost_per_km,
    battery_range,
):
    """Create a simple summary for one tested configuration."""
    longest_route = get_longest_used_route(vehicle_results)
    battery_feasible = longest_route <= battery_range

    if battery_feasible:
        recommended_battery_range = battery_range
    else:
        recommended_battery_range = longest_route

    return {
        "vehicles": num_vehicles,
        "capacity": vehicle_capacity,
        "vehicle_results": vehicle_results,
        "longest_route": longest_route,
        "total_cost": get_total_cost(vehicle_results, cost_per_km),
        "battery_feasible": battery_feasible,
        "recommended_battery_range": recommended_battery_range,
    }


def get_candidate_vehicle_counts(current_vehicles, current_capacity, total_demand):
    """Return a practical set of vehicle counts to test."""
    if total_demand > current_vehicles * current_capacity:
        minimum_vehicle_count = math.ceil(total_demand / current_capacity)
        return list(range(current_vehicles, minimum_vehicle_count + 1))

    return list(range(1, current_vehicles + 1))


def get_candidate_capacities(
    current_capacity,
    candidate_vehicle_counts,
    total_demand,
):
    """Return a small set of useful capacity values to test."""
    candidate_capacities = {current_capacity}

    for vehicle_count in candidate_vehicle_counts:
        required_capacity = math.ceil(total_demand / vehicle_count)
        if required_capacity >= current_capacity:
            candidate_capacities.add(required_capacity)

    return sorted(candidate_capacities)


def generate_candidate_configurations(
    current_vehicles,
    current_capacity,
    total_demand,
):
    """Return alternative fleet settings to test."""
    candidate_configurations = []
    candidate_vehicle_counts = get_candidate_vehicle_counts(
        current_vehicles,
        current_capacity,
        total_demand,
    )
    candidate_capacities = get_candidate_capacities(
        current_capacity,
        candidate_vehicle_counts,
        total_demand,
    )

    for vehicle_count in candidate_vehicle_counts:
        for capacity in candidate_capacities:
            is_current_configuration = (
                vehicle_count == current_vehicles
                and capacity == current_capacity
            )
            if is_current_configuration:
                continue

            if vehicle_count * capacity < total_demand:
                continue

            candidate_configurations.append(
                {
                    "vehicles": vehicle_count,
                    "capacity": capacity,
                }
            )

    return candidate_configurations


def evaluate_configuration(
    distance_matrix,
    demands,
    num_vehicles,
    vehicle_capacity,
    total_demand,
    df,
    cost_per_km,
    battery_range,
    pywrapcp,
    routing_enums_pb2,
):
    """Solve and summarize one candidate configuration."""
    if num_vehicles * vehicle_capacity < total_demand:
        return None

    vehicle_results = solve_basic_routing(
        distance_matrix,
        demands,
        num_vehicles,
        vehicle_capacity,
        df,
        pywrapcp,
        routing_enums_pb2,
    )

    if not vehicle_results:
        return None

    return build_configuration_result(
        vehicle_results,
        num_vehicles,
        vehicle_capacity,
        cost_per_km,
        battery_range,
    )


def get_cost_savings(current_total_cost, optimized_total_cost):
    """Return rounded savings when the current cost is available."""
    if current_total_cost is None:
        return None

    return max(round(current_total_cost - optimized_total_cost, 2), 0)


def get_change_details(
    configuration,
    current_vehicles,
    current_capacity,
    battery_range,
):
    """Return simple change metrics relative to the current setup."""
    vehicle_change = abs(configuration["vehicles"] - current_vehicles)
    capacity_change = abs(configuration["capacity"] - current_capacity)
    battery_change = max(
        0,
        configuration["recommended_battery_range"] - battery_range,
    )
    changed_fields = 0

    if vehicle_change > 0:
        changed_fields += 1
    if capacity_change > 0:
        changed_fields += 1
    if battery_change > 0:
        changed_fields += 1

    return {
        "vehicle_change": vehicle_change,
        "capacity_change": capacity_change,
        "battery_change": battery_change,
        "changed_fields": changed_fields,
    }


def select_smallest_change_configuration(
    tested_configurations,
    current_vehicles,
    current_capacity,
    battery_range,
):
    """Pick the feasible option that stays closest to the current setup."""

    def change_score(configuration):
        change_details = get_change_details(
            configuration,
            current_vehicles,
            current_capacity,
            battery_range,
        )
        fleet_changed = (
            change_details["vehicle_change"] > 0
            or change_details["capacity_change"] > 0
        )

        return (
            0 if not fleet_changed else 1,
            change_details["changed_fields"],
            change_details["vehicle_change"] + change_details["capacity_change"],
            change_details["battery_change"],
            round(configuration["total_cost"], 2),
        )

    return min(tested_configurations, key=change_score)


def is_drastic_change(
    configuration,
    current_vehicles,
    current_capacity,
    battery_range,
):
    """Return True when a tested option moves far from the current setup."""
    change_details = get_change_details(
        configuration,
        current_vehicles,
        current_capacity,
        battery_range,
    )

    return (
        change_details["vehicle_change"] >= 2
        or change_details["capacity_change"] > current_capacity
        or (
            change_details["vehicle_change"] > 0
            and change_details["capacity_change"] > 0
        )
    )


def has_significant_cost_advantage(current_total_cost, candidate_total_cost):
    """Return True when a larger change produces meaningful savings."""
    if current_total_cost in (None, 0):
        return False

    savings_amount = get_cost_savings(current_total_cost, candidate_total_cost)
    savings_ratio = savings_amount / current_total_cost

    return savings_ratio >= 0.15


def select_best_configuration(
    tested_configurations,
    current_configuration,
    current_vehicles,
    current_capacity,
    battery_range,
):
    """Pick a practical recommendation that stays close to the current setup."""
    if not tested_configurations:
        return None

    if current_configuration is None:
        return select_smallest_change_configuration(
            tested_configurations,
            current_vehicles,
            current_capacity,
            battery_range,
        )

    if not current_configuration["battery_feasible"]:
        return current_configuration

    current_total_cost = current_configuration["total_cost"]
    cost_saving_configurations = []

    for configuration in tested_configurations:
        if configuration == current_configuration:
            continue

        savings_amount = get_cost_savings(
            current_total_cost,
            configuration["total_cost"],
        )
        if savings_amount and savings_amount > 0:
            cost_saving_configurations.append(configuration)

    if not cost_saving_configurations:
        return current_configuration

    practical_configurations = []
    major_change_configurations = []

    for configuration in cost_saving_configurations:
        if is_drastic_change(
            configuration,
            current_vehicles,
            current_capacity,
            battery_range,
        ):
            if has_significant_cost_advantage(
                current_total_cost,
                configuration["total_cost"],
            ):
                major_change_configurations.append(configuration)
        else:
            practical_configurations.append(configuration)

    best_practical_configuration = None
    if practical_configurations:
        best_practical_configuration = select_smallest_change_configuration(
            practical_configurations,
            current_vehicles,
            current_capacity,
            battery_range,
        )

    best_major_change_configuration = None
    if major_change_configurations:
        best_major_change_configuration = min(
            major_change_configurations,
            key=lambda configuration: round(configuration["total_cost"], 2),
        )

    if best_practical_configuration and best_major_change_configuration:
        practical_savings = get_cost_savings(
            current_total_cost,
            best_practical_configuration["total_cost"],
        )
        major_change_savings = get_cost_savings(
            current_total_cost,
            best_major_change_configuration["total_cost"],
        )
        clear_extra_savings = round(
            major_change_savings - practical_savings,
            2,
        )

        if clear_extra_savings >= current_total_cost * 0.05:
            return best_major_change_configuration

        return best_practical_configuration

    if best_practical_configuration:
        return best_practical_configuration

    if best_major_change_configuration:
        return best_major_change_configuration

    return current_configuration


def format_cost_value(amount):
    """Return a display-friendly cost string."""
    if amount is None:
        return "Not available"

    return f"{amount:.2f}"


def get_current_feasibility_text(
    current_configuration,
    current_capacity_feasible,
):
    """Return a friendly feasibility label for the current setup."""
    if not current_capacity_feasible:
        return "Capacity constraint not met"

    if current_configuration is None:
        return "Not available"

    if current_configuration["battery_feasible"]:
        return "Feasible under current battery range"

    return "Not feasible under current battery range"


def get_recommendation_explanation(
    current_configuration,
    recommended_configuration,
    current_vehicles,
    current_capacity,
    battery_range,
):
    """Build one short professional explanation sentence."""
    recommended_vehicles = recommended_configuration["vehicles"]
    recommended_capacity = recommended_configuration["capacity"]
    recommended_battery_range = recommended_configuration["recommended_battery_range"]
    same_fleet = (
        recommended_vehicles == current_vehicles
        and recommended_capacity == current_capacity
    )
    same_battery = recommended_battery_range == battery_range

    if current_configuration is None:
        if recommended_vehicles == current_vehicles:
            return (
                "This recommendation keeps the fleet size and increases "
                "capacity enough to serve the demand."
            )

        if recommended_capacity == current_capacity:
            return (
                "This recommendation keeps the current capacity and adds "
                "vehicles to serve the demand."
            )

        return (
            "This recommendation makes the smallest practical fleet change "
            "needed to serve the demand."
        )

    if recommended_vehicles < current_vehicles:
        return "This configuration reduces fleet size to improve efficiency and lower cost."

    if not current_configuration["battery_feasible"]:
        return (
            "This recommendation keeps the current vehicles and capacity and "
            "only increases battery range to make routing feasible."
        )

    savings_amount = get_cost_savings(
        current_configuration["total_cost"],
        recommended_configuration["total_cost"],
    )
    saves_cost = savings_amount and savings_amount > 0

    if same_fleet and same_battery:
        return (
            "This configuration already provides the most practical option "
            "among the tested alternatives."
        )

    if is_drastic_change(
        recommended_configuration,
        current_vehicles,
        current_capacity,
        battery_range,
    ):
        return (
            "This recommendation makes a larger change because it provides a "
            "clear efficiency improvement."
        )

    if saves_cost:
        return "This recommendation stays close to the current setup while reducing cost."

    return "This recommendation makes the smallest practical change from the current setup."


# Show the main dashboard title.
st.title("EV Routing Optimization Dashboard")
st.markdown("---")

# Name of the dataset file.
csv_file = "deliveries.csv"


try:
    # Load the delivery data into a pandas DataFrame.
    df = pd.read_csv(csv_file)

    # Hide unnecessary noise
    with st.expander("View Delivery Data and Summary"):
        st.dataframe(df, use_container_width=True)
        st.write(f"**Rows:** {df.shape[0]} | **Columns:** {df.shape[1]}")

    # Sidebar inputs for the routing settings.
    st.sidebar.header("Routing Constraints")
    num_vehicles = st.sidebar.number_input(
        "Number of vehicles",
        min_value=1,
        max_value=50,
        value=2,
        step=1,
    )
    vehicle_capacity = st.sidebar.number_input(
        "Vehicle capacity",
        min_value=1,
        max_value=1000,
        value=5,
        step=1,
    )
    cost_per_km = st.sidebar.number_input(
        "Cost per km",
        min_value=0.0,
        max_value=10000.0,
        value=10.0,
        step=1.0,
    )
    battery_range = st.sidebar.number_input(
        "Battery range (km)",
        min_value=1,
        max_value=10000,
        value=100,
        step=1,
    )

    st.header("Basic Route Optimization")

    try:
        from ortools.constraint_solver import pywrapcp, routing_enums_pb2

        # Build the distance matrix from the x and y coordinates in the CSV.
        coordinates = list(zip(df["x_coord"], df["y_coord"]))
        distance_matrix = compute_distance_matrix(coordinates)
        demands = df["demand"].astype(int).tolist()
        total_demand = sum(demands)
        total_available_capacity = num_vehicles * vehicle_capacity

        current_capacity_feasible = total_demand <= total_available_capacity
        current_vehicle_results = None
        current_configuration = None
        current_total_cost = None

        if not current_capacity_feasible:
            st.warning(
                "The current number of vehicles and vehicle capacity cannot serve "
                "the total delivery demand."
            )
        else:
            current_vehicle_results = solve_basic_routing(
                distance_matrix,
                demands,
                num_vehicles,
                vehicle_capacity,
                df,
                pywrapcp,
                routing_enums_pb2,
            )

            if current_vehicle_results:
                current_total_cost = get_total_cost(
                    current_vehicle_results,
                    cost_per_km,
                )
                current_configuration = build_configuration_result(
                    current_vehicle_results,
                    num_vehicles,
                    vehicle_capacity,
                    cost_per_km,
                    battery_range,
                )
            else:
                st.warning(
                    "No route solution was found for the current number of "
                    "vehicles and vehicle capacity."
                )

        tested_configurations = []
        if current_configuration:
            tested_configurations.append(current_configuration)

        should_test_candidates = (
            current_configuration is None
            or current_configuration["battery_feasible"]
        )

        if should_test_candidates:
            candidate_configurations = generate_candidate_configurations(
                num_vehicles,
                vehicle_capacity,
                total_demand,
            )

            for candidate in candidate_configurations:
                tested_configuration = evaluate_configuration(
                    distance_matrix,
                    demands,
                    candidate["vehicles"],
                    candidate["capacity"],
                    total_demand,
                    df,
                    cost_per_km,
                    battery_range,
                    pywrapcp,
                    routing_enums_pb2,
                )
                if tested_configuration:
                    tested_configurations.append(tested_configuration)

        recommended_configuration = select_best_configuration(
            tested_configurations,
            current_configuration,
            num_vehicles,
            vehicle_capacity,
            battery_range,
        )

        if recommended_configuration:
            optimized_vehicle_results = recommended_configuration["vehicle_results"]
            optimized_total_cost = recommended_configuration["total_cost"]
            current_battery_feasible = (
                current_configuration["battery_feasible"]
                if current_configuration
                else False
            )
            
            # Identify how many vehicles are actually used (demand > 0)
            actual_vehicles_used = len([v for v in optimized_vehicle_results if v["demand"] > 0])
            
            # Ensure the same configuration is used everywhere
            recommended_configuration["vehicles"] = actual_vehicles_used
            
            # Set recommended_vehicles to the number of vehicles that actually serve demand
            recommended_vehicles = actual_vehicles_used
            recommended_capacity = recommended_configuration["capacity"]
            recommended_battery_value = recommended_configuration["recommended_battery_range"]
            
            recommended_battery_feasible = is_battery_feasible(
                optimized_vehicle_results,
                recommended_battery_value,
            )
            estimated_savings = get_cost_savings(
                current_total_cost,
                optimized_total_cost,
            )
            explanation = get_recommendation_explanation(
                current_configuration,
                recommended_configuration,
                num_vehicles,
                vehicle_capacity,
                battery_range,
            )
            
            optimized_vehicle_details = add_vehicle_metrics(
                optimized_vehicle_results, cost_per_km, recommended_battery_value
            )

            # --- Layout Polish ---
            
            if "show_map" not in st.session_state:
                st.session_state.show_map = False
                
            def toggle_map():
                st.session_state.show_map = not st.session_state.show_map
            
            if st.session_state.show_map:
                st.subheader("Route Map (Focused View)")
                st.button("Close Map", on_click=toggle_map, key="close_map_top", type="primary")
                
                if not optimized_vehicle_details:
                    st.info("Run optimization to view route map")
                else:
                    # Interactive route map using Folium
                    try:
                        import folium
                        from streamlit_folium import st_folium
                        
                        # Center map near the depot
                        depot_y = df.iloc[0]["y_coord"]
                        depot_x = df.iloc[0]["x_coord"]
                        
                        m = folium.Map(location=[depot_y, depot_x], zoom_start=4)
                        
                        # Add delivery point markers (excluding depot)
                        for idx, row in df.iloc[1:].iterrows():
                            folium.Marker(
                                location=[row["y_coord"], row["x_coord"]],
                                popup=f"Location {int(row['location_id'])} (Demand: {row['demand']})",
                                icon=folium.Icon(color="blue", icon="info-sign")
                            ).add_to(m)
                        
                        # Add depot marker on top
                        folium.Marker(
                            location=[depot_y, depot_x],
                            popup="Depot",
                            icon=folium.Icon(color="red", icon="home")
                        ).add_to(m)
                        
                        colors = ['blue', 'green', 'purple', 'orange', 'cadetblue', 'darkred', 'darkblue', 'pink']
                        used_vehicles = [v for v in optimized_vehicle_details if v["demand"] > 0]
                        
                        # Draw routes
                        for i, vehicle in enumerate(used_vehicles):
                            route = vehicle['route']
                            color = colors[i % len(colors)]
                            
                            route_coords = []
                            for node in route:
                                node_row = df.loc[df['location_id'] == node]
                                if not node_row.empty:
                                    node_y = node_row['y_coord'].values[0]
                                    node_x = node_row['x_coord'].values[0]
                                    route_coords.append([node_y, node_x])
                            
                            if route_coords:
                                folium.PolyLine(
                                    locations=route_coords,
                                    color=color,
                                    weight=4,
                                    opacity=0.8,
                                    tooltip=f"Vehicle {vehicle['vehicle_id']} Route"
                                ).add_to(m)
                        
                        # Fit map bounds to all locations automatically
                        min_y, max_y = df["y_coord"].min(), df["y_coord"].max()
                        min_x, max_x = df["x_coord"].min(), df["x_coord"].max()
                        m.fit_bounds([[min_y, min_x], [max_y, max_x]])
                        
                        # Render the map
                        st_folium(m, width=1200, height=750, use_container_width=True)
                        
                    except ImportError:
                        st.warning(
                            "Folium or streamlit-folium is not installed. "
                            "Please install 'folium' and 'streamlit-folium' to view the interactive map."
                        )
            else:
                st.subheader("Optimized KPIs")
                kpi1, kpi2, kpi3, kpi4 = st.columns(4)
                
                optimized_total_distance = get_total_distance(optimized_vehicle_results)
                is_fully_feasible = current_capacity_feasible and recommended_battery_feasible
                feasibility_text = "✅ Feasible" if is_fully_feasible else "❌ Not Feasible"
                
                kpi1.metric("Total Distance", f"{optimized_total_distance} km")
                kpi2.metric("Total Cost (₹)", format_cost_value(optimized_total_cost))
                kpi3.metric("Vehicles Used", recommended_vehicles)
                kpi4.metric("Feasibility", feasibility_text)
                
                st.divider()
                st.subheader("Current Scenario")
                col1, col2, col3, col4 = st.columns(4)
                col1.metric("Vehicles", num_vehicles)
                col2.metric("Capacity / Vehicle", vehicle_capacity)
                col3.metric("Battery Range", f"{battery_range} km")
                col4.metric("Total Cost", format_cost_value(current_total_cost))
    
                st.divider()
                st.subheader("Recommended Changes")
                col1, col2, col3 = st.columns(3)
                col1.metric("Vehicles", recommended_vehicles)
                col2.metric("Capacity / Vehicle", recommended_capacity)
                if recommended_battery_value > battery_range:
                    col3.metric("Battery Range", f"{recommended_battery_value} km")
                else:
                    col3.metric("Battery Range", f"{battery_range} km")
                    
                st.info(f"**Recommendation:** {explanation}")
    
                st.divider()
                st.subheader("Expected Impact")
                col1, col2, col3 = st.columns(3)
                col1.metric("Current Cost", format_cost_value(current_total_cost))
                col2.metric("Optimized Cost", format_cost_value(optimized_total_cost))
                col3.metric("Estimated Savings", format_cost_value(estimated_savings))
                
                if estimated_savings == 0:
                    st.write("**Cost Impact:** Current configuration is already near-optimal. No cost reduction identified.")
                elif estimated_savings is None:
                    st.write("**Cost Impact:** Current setup is not cost-comparable.")
                    
                st.write(
                    f"**Current Battery Feasibility:** "
                    f"{get_current_feasibility_text(current_configuration, current_capacity_feasible)}"
                )
                st.write(
                    f"**Recommended Battery Feasibility:** "
                    f"{get_feasibility_label(recommended_battery_feasible)}"
                )
    
                if (
                    current_configuration
                    and not current_battery_feasible
                    and recommended_battery_feasible
                ):
                    st.write(
                        "**Operational Impact:** "
                        "Battery-feasible routing achieved."
                    )
    
                st.divider()
                st.subheader("Detailed Vehicle Breakdown")
                
                for vehicle in optimized_vehicle_details:
                    with st.expander(f"Vehicle {vehicle['vehicle_id']} (Cost: {format_cost_value(vehicle['cost'])})"):
                        v_col1, v_col2 = st.columns(2)
                        with v_col1:
                            st.write(f"**Distance:** {vehicle['distance']} km")
                            st.write(f"**Demand Served:** {vehicle['demand']}")
                        with v_col2:
                            st.write(f"**Battery Status:** {vehicle['battery_status']}")
                        st.write(f"**Route:** {format_route(vehicle['route'])}")
    
                st.write("<br><br>", unsafe_allow_html=True)
                st.button("Show Route Map", on_click=toggle_map, use_container_width=True, type="primary")

        else:
            st.warning(
                "A recommended routing solution could not be generated for "
                "the current data."
            )

    except ImportError:
        st.error(
            "OR-Tools is not installed. Please install it to run route optimization."
        )

except FileNotFoundError:
    # Show a clear message if the CSV file is missing.
    st.error(f"Error: '{csv_file}' was not found in the project folder.")
except Exception as error:
    # Catch any other unexpected issue while loading the app.
    st.error(f"An unexpected error occurred: {error}")
