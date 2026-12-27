# Robot physical dimensions
WHEEL_RADIUS = 0.05
WHEEL_SEPARATION = 0.30


def inverse_kinematics(linear, angular):

    left = (
        linear - angular * WHEEL_SEPARATION / 2
    ) / WHEEL_RADIUS

    right = (
        linear + angular * WHEEL_SEPARATION / 2
    ) / WHEEL_RADIUS

    return left, right


def forward_kinematics(left, right):

    linear = WHEEL_RADIUS * (right + left) / 2

    angular = (
        WHEEL_RADIUS * (right - left)
    ) / WHEEL_SEPARATION

    return linear, angular


def main():

    test_cases = [
        ('Move forward', 0.30, 0.0),
        ('Turn left', 0.30, 0.50),
        ('Turn right', 0.30, -0.50),
        ('Rotate in place', 0.0, 1.0),
        ('Stop', 0.0, 0.0)
    ]

    for name, linear, angular in test_cases:

        left, right = inverse_kinematics(
            linear, angular
        )

        calculated_linear, calculated_angular = (
            forward_kinematics(left, right)
        )

        print(f'\nTest: {name}')

        print(f'Left wheel: {left:.2f} rad/s')
        print(f'Right wheel: {right:.2f} rad/s')

        print(
            f'Calculated linear velocity: '
            f'{calculated_linear:.2f} m/s'
        )

        print(
            f'Calculated angular velocity: '
            f'{calculated_angular:.2f} rad/s'
        )


if __name__ == '__main__':
    main()