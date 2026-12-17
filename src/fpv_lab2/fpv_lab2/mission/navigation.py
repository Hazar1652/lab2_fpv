import math
# обчислення цілі
def calc_target(x0, y0, dx, dy, sign):
    x_target = x0 + sign * dx
    y_target = y0 + sign * dy
    return x_target,y_target


def distant_way_to_target(x,y,x_target,y_target):
    # d = √((x_target − x)² + (y_target − y)²)
    # Теорема піфагора
    # наскільки ціль далі від дрона по кожній осі(x,y)
    x = x_target - x
    y= y_target - y
    distance_to_target = math.hypot(x, y)
    return distance_to_target


def direction_to_target(x, y, x_target, y_target):
    diff_x = x_target - x
    diff_y = y_target - y
    distance = distant_way_to_target(x, y, x_target, y_target)
    if distance < 1e-6:
        return 0.0, 0.0
    return diff_x / distance, diff_y / distance
    