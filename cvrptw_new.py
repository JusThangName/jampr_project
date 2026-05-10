import pygame
import math
from ortools.constraint_solver import pywrapcp, routing_enums_pb2

# =========================
# 1. GIẢI CVRP-TW (OR-TOOLS)
# =========================
def solve_cvrptw():
    data = {}

    # Tọa độ (map)
    data["locations"] = [
        (400, 300),  # depot
        (200, 200),  # điểm 1
        (600, 200),  # điểm 2
        (200, 400),  # điểm 3
        (600, 400),  # điểm 4
        (500, 300),  # điểm 5
        (100, 300),  # điểm 6
    ]
    # ===== THÊM DEMAND (NHU CẦU HÀNG HÓA) =====
    data["demands"] = [
        0,   # depot không cần giao hàng
        4,   # điểm 1 cần 5 đơn vị
        6,   # điểm 2 cần 8 đơn vị
        5,   # điểm 3 cần 6 đơn vị
        5,   # điểm 4 cần 7 đơn vị
        3,   # điểm 5 cần 4 đơn vị
        7,   # điểm 6 cần 9 đơn vị
    ]
    # Time window (min, max)
    data["time_windows"] = [
        (0, 200),   # depot
        (10, 40),   # điểm 1
        (20, 50),   # điểm 2
        (30, 70),   # điểm 3
        (50, 100),  # điểm 4
        (15, 60),   # điểm 5 (thêm TW cho điểm mới)
        (40, 80),   # điểm 6 (thêm TW cho điểm mới)
    ]
    data["num_vehicles"] = 2
    data["depot"] = 0

    # ===== THÊM SỨC CHỨA CHO MỖI XE =====
    data["vehicle_capacities"] = [15, 15]  # Mỗi xe chở tối đa 15 đơn vị

    # Hàm khoảng cách
    def distance(a, b):
        return int(math.hypot(a[0] - b[0], a[1] - b[1]) / 10)

    # Ma trận khoảng cách
    dist_matrix = [
        [distance(a, b) for b in data["locations"]]
        for a in data["locations"]
    ]

    # Routing
    manager = pywrapcp.RoutingIndexManager(
        len(dist_matrix), 
        data["num_vehicles"], 
        data["depot"]
    )
    routing = pywrapcp.RoutingModel(manager)

    # ===== 1. CALLBACK KHOẢNG CÁCH =====
    def distance_callback(from_i, to_i):
        return dist_matrix[manager.IndexToNode(from_i)][manager.IndexToNode(to_i)]

    transit_cb = routing.RegisterTransitCallback(distance_callback)
    routing.SetArcCostEvaluatorOfAllVehicles(transit_cb)

    # ===== 2. CALLBACK DEMAND (TẢI TRỌNG) =====
    def demand_callback(from_index):
        """Trả về demand tại node from_index"""
        from_node = manager.IndexToNode(from_index)
        return data["demands"][from_node]

    demand_cb = routing.RegisterUnaryTransitCallback(demand_callback)
    
    # Thêm Dimension cho tải trọng
    routing.AddDimensionWithVehicleCapacity(
        demand_cb,
        0,  # null capacity slack (không cho phép chở vượt)
        data["vehicle_capacities"],  # sức chứa mỗi xe
        True,  # start cumul to zero (bắt đầu với tải trọng = 0)
        "Capacity"
    )
    capacity_dim = routing.GetDimensionOrDie("Capacity")

    # ===== 3. TIME WINDOW DIMENSION =====
    routing.AddDimension(
        transit_cb,
        30,   # waiting time tối đa
        100,  # max time
        False,
        "Time"
    )

    time_dim = routing.GetDimensionOrDie("Time")

    for i, tw in enumerate(data["time_windows"]):
        index = manager.NodeToIndex(i)
        time_dim.CumulVar(index).SetRange(tw[0], tw[1])

    # ===== 4. SOLVE =====
    search = pywrapcp.DefaultRoutingSearchParameters()
    search.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
    search.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
    search.time_limit.seconds = 5

    solution = routing.SolveWithParameters(search)

    routes = []
    if solution:
        print(f"Objective value (tổng quãng đường): {solution.ObjectiveValue()}")
        
        for v in range(data["num_vehicles"]):
            index = routing.Start(v)
            route = []
            total_load = 0
            route_time = 0
            
            while not routing.IsEnd(index):
                node = manager.IndexToNode(index)
                route.append(node)
                
                # Tính tải trọng tích lũy
                if node != data["depot"]:
                    total_load += data["demands"][node]
                
                # Lấy thời gian đến
                time_var = time_dim.CumulVar(index)
                route_time = solution.Min(time_var)
                
                index = solution.Value(routing.NextVar(index))
            
            route.append(0)  # quay về depot
            
            # In thông tin chi tiết
            print(f"\n🚚 Xe {v}:")
            print(f"   Lộ trình: {route}")
            print(f"   Tổng tải: {total_load}/{data['vehicle_capacities'][v]}")
            
            routes.append(route)
    else:
        print("❌ Không tìm thấy lời giải!")
        # Fallback: chia đơn giản nếu không có solution
        routes = [
            [0, 1, 3, 6, 0],
            [0, 2, 5, 4, 0]
        ]

    return data, routes


# =========================
# 2. PYGAME ANIMATION (GIỮ NGUYÊN)
# =========================
def run_animation(data, routes):
    pygame.init()
    screen = pygame.display.set_mode((800, 600))
    pygame.display.set_caption("CVRP-TW - OR-Tools + Pygame")

    clock = pygame.time.Clock()
    font = pygame.font.Font(None, 24)

    colors = [(0, 150, 255), (255, 150, 0), (200, 0, 200)]

    def create_vehicles():
        vehicles = []
        for i, route in enumerate(routes):
            vehicles.append({
                "route": route,
                "index": 0,
                "pos": list(data["locations"][route[0]]),
                "color": colors[i % len(colors)],
                "current_load": 0,
                "capacity": data["vehicle_capacities"][i]
            })
        return vehicles

    vehicles = create_vehicles()

    running = True
    while running:
        screen.fill((30, 30, 30))

        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_r:
                    vehicles = create_vehicles()

        # Vẽ điểm và hiển thị demand
        for i, loc in enumerate(data["locations"]):
            if i == 0:
                pygame.draw.circle(screen, (255, 0, 0), loc, 12)  # Depot to hơn
                text = font.render("DEPOT", True, (255, 255, 255))
                screen.blit(text, (loc[0] - 30, loc[1] - 25))
            else:
                pygame.draw.circle(screen, (0, 255, 0), loc, 8)
                # Hiển thị demand và time window
                demand_text = font.render(f"D:{data['demands'][i]}", True, (200, 200, 200))
                tw_text = font.render(f"TW:{data['time_windows'][i]}", True, (150, 150, 150))
                screen.blit(demand_text, (loc[0] + 10, loc[1] - 20))
                screen.blit(tw_text, (loc[0] + 10, loc[1] - 5))

        # Vẽ đường đi
        for v_idx, route in enumerate(routes):
            if len(route) > 1:
                points = [data["locations"][node] for node in route]
                pygame.draw.lines(screen, colors[v_idx % len(colors)], False, points, 2)

        # Animate xe
        for v in vehicles:
            if v["index"] < len(v["route"]) - 1:
                current_node = v["route"][v["index"]]
                next_node = v["route"][v["index"] + 1]
                
                target = data["locations"][next_node]
                
                dx = target[0] - v["pos"][0]
                dy = target[1] - v["pos"][1]
                dist = math.hypot(dx, dy)

                if dist < 2:
                    v["index"] += 1
                    # Cập nhật tải trọng khi đến điểm mới
                    if next_node != 0:  # Không phải depot
                        v["current_load"] += data["demands"][next_node]
                    else:
                        v["current_load"] = 0  # Reset khi về depot
                else:
                    speed = 0.03
                    v["pos"][0] += dx * speed
                    v["pos"][1] += dy * speed

            # Vẽ xe
            pygame.draw.circle(screen, v["color"], 
                             (int(v["pos"][0]), int(v["pos"][1])), 8)
            
            # Hiển thị tải trọng hiện tại trên xe
            load_text = font.render(f"{v['current_load']}/{v['capacity']}", 
                                   True, (255, 255, 255))
            screen.blit(load_text, (int(v["pos"][0]) - 20, int(v["pos"][1]) - 25))

        pygame.display.flip()
        clock.tick(60)

    pygame.quit()


# =========================
# 3. MAIN
# =========================
if __name__ == "__main__":
    data, routes = solve_cvrptw()
    run_animation(data, routes)