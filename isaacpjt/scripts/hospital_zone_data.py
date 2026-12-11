"""Shared hospital zone coordinates and a corridor-following coverage route."""

ALL_ZONES = [
    ("Lobby_WestWait", -4.5, 0.8),
    ("Lobby_Center", 1.8, 2.0),
    ("Lobby_EastEntry", 4.6, -1.2),
    ("Lobby_ReceptionW", -0.6, 4.4),
    ("Lobby_ReceptionE", 4.2, 4.2),
    ("MainHall_1", -2.5, 1.9),
    ("MainHall_2", -6.5, 2.0),
    ("MainHall_3", -11.0, 2.0),
    ("MainHall_4", -15.5, 2.0),
    ("MainHall_5", -20.0, 2.2),
    ("Corr_Central1", -4.8, 5.1),
    ("Corr_Central2", -9.4, 5.1),
    ("Corr_Central3", -14.2, 5.1),
    ("Corr_Central4", -19.2, 5.1),
    ("Corr_Central5", -24.2, 5.1),
    ("Corr_North1", -7.5, 12.4),
    ("Corr_North2", -15.5, 12.4),
    ("Corr_WestConn", -30.5, 10.5),
    ("Room_CS1", -24.8, 8.85),
    ("Room_CS2", -21.3, 8.85),
    ("Room_CS3", -17.8, 8.85),
    ("Room_CS4", -14.3, 8.85),
    ("Room_CS5", -10.8, 8.85),
    ("Room_CS6", -7.3, 8.85),
    ("Room_CS7", -3.8, 8.85),
    ("Room_CS8", -0.3, 8.85),
    ("Room_CN1", -23.5, 15.85),
    ("Room_CN2", -20.0, 15.85),
    ("Room_CN3", -16.5, 15.85),
    ("Room_CN4", -13.0, 15.85),
    ("Room_CN5", -9.5, 15.85),
    ("Room_CN6", -6.0, 15.85),
    ("Room_CN7", -2.5, 15.85),
    ("Room_CN8", 1.0, 15.85),
    ("Corr_WestWing1", -40.3, 11.5),
    ("Corr_WestWing2", -40.3, 18.0),
    ("Corr_WestWing3", -40.3, 24.5),
    ("Corr_WestWing4", -40.3, 31.0),
    ("Room_WW1", -45.2, 10.6),
    ("Room_WW2", -45.2, 14.3),
    ("Room_WW3", -45.2, 18.0),
    ("Room_WW4", -45.2, 21.7),
    ("Room_WW5", -45.2, 25.4),
    ("Room_WW6", -45.2, 29.1),
    ("Room_WW7", -45.2, 32.8),
    ("Room_WE1", -35.5, 14.3),
    ("Room_WE2", -35.5, 18.0),
    ("Room_WE3", -35.5, 21.7),
    ("Room_WE4", -35.5, 25.4),
    ("Room_WE5", -35.5, 29.1),
    ("Room_WE6", -35.5, 32.8),
    ("Room_SE1", 11.1, -2.5),
    ("Room_SE2", 11.1, 0.7),
    ("Room_SE3", 11.1, 4.2),
    ("Corr_EastWing1", 19.0, 2.0),
    ("Corr_EastWing2", 19.0, 10.0),
    ("Corr_EastWing3", 19.0, 18.0),
    ("Corr_EastWing4", 19.0, 26.5),
    ("Room_EW1", 14.5, 13.9),
    ("Room_EW2", 14.5, 17.6),
    ("Room_EW3", 14.5, 21.3),
    ("Room_EW4", 14.5, 25.0),
    ("Room_EW5", 14.5, 28.8),
    ("Room_EE1", 23.6, 5.3),
    ("Room_EE2", 23.6, 10.3),
    ("Room_EE3", 23.6, 13.9),
    ("Room_EE4", 23.6, 17.6),
    ("Room_EE5", 23.6, 21.3),
    ("Room_EE6", 23.6, 25.0),
    ("Room_EE7", 23.6, 28.8),
]


def build_hospital_patrol_route() -> list[tuple[str | None, float, float]]:
    """Return zone captures and connector points in a corridor-following order."""
    zones = {name: (x, y) for name, x, y in ALL_ZONES}
    route: list[tuple[str | None, float, float]] = []
    visited: set[str] = set()

    def connector(x: float, y: float) -> None:
        route.append((None, x, y))

    def visit(name: str) -> None:
        if name in visited:
            raise ValueError(f"Hospital zone appears more than once in route: {name}")
        if name not in zones:
            raise ValueError(f"Unknown hospital zone in route: {name}")
        x, y = zones[name]
        route.append((name, x, y))
        visited.add(name)

    visit("Lobby_EastEntry")
    visit("Lobby_Center")
    connector(*zones["Lobby_EastEntry"])
    connector(11.1, -1.2)
    for name in ("Room_SE1", "Room_SE2"):
        visit(name)
    connector(11.1, 2.0)
    visit("Room_SE3")
    connector(11.1, 2.0)

    east_names = [
        name
        for name in zones
        if name.startswith(("Corr_EastWing", "Room_EW", "Room_EE"))
    ]
    for name in sorted(east_names, key=lambda item: (zones[item][1], item)):
        x, y = zones[name]
        connector(19.0, y)
        visit(name)
        if name.startswith(("Room_EW", "Room_EE")):
            connector(19.0, y)
    connector(11.1, 2.0)
    connector(*zones["Lobby_Center"])

    for name in ("Lobby_ReceptionE", "Lobby_ReceptionW", "Lobby_WestWait"):
        visit(name)
    for index in range(1, 6):
        visit(f"MainHall_{index}")

    connector(-20.0, 5.1)
    for index in range(5, 0, -1):
        visit(f"Corr_Central{index}")

    connector(-24.8, 5.1)
    south_rooms = sorted(
        (name for name in zones if name.startswith("Room_CS")),
        key=lambda item: zones[item][0],
    )
    for name in south_rooms:
        x, _ = zones[name]
        connector(x, 5.1)
        visit(name)
        connector(x, 5.1)

    connector(-7.5, 5.1)
    connector(*zones["Corr_North1"])
    visit("Corr_North1")
    north_names = [
        name for name in zones if name.startswith(("Corr_North2", "Room_CN"))
    ]
    for name in sorted(north_names, key=lambda item: zones[item][0], reverse=True):
        _, y = zones[name]
        connector(zones[name][0], y - (3.45 if name.startswith("Room_CN") else 0.0))
        visit(name)
        if name.startswith("Room_CN"):
            connector(zones[name][0], y - 3.45)

    connector(-27.0, 12.4)
    visit("Corr_WestConn")
    connector(-40.3, 11.5)
    west_names = [
        name
        for name in zones
        if name.startswith(("Corr_WestWing", "Room_WW", "Room_WE"))
    ]
    for name in sorted(west_names, key=lambda item: (zones[item][1], item)):
        x, y = zones[name]
        if name.startswith("Corr_WestWing"):
            connector(-40.3, y)
            visit(name)
        else:
            connector(-40.3, y)
            visit(name)
            connector(-40.3, y)

    missing = set(zones) - visited
    if missing:
        raise ValueError(f"Hospital patrol route does not cover zones: {sorted(missing)}")
    return route
