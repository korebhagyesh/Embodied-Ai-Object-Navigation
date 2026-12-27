import json
import sqlite3
from pathlib import Path

import pandas as pd
import streamlit as st
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

ROOT = Path(__file__).resolve().parents[1]
DB = ROOT / "data/inventory.db"

st.set_page_config(
    page_title="Warehouse Inventory Inspection",
    page_icon="📦",
    layout="wide"
)

st.title("Autonomous Warehouse Inventory Inspection")
st.caption("ROS 2 | RGB-D Perception | Nav2 | Inventory Analytics")

if st.button("Refresh inspection records"):
    st.rerun()

if not DB.exists():
    st.info("Run an inventory mission to generate inspection records.")
    st.stop()

with sqlite3.connect(DB.as_uri() + "?mode=ro", uri=True) as conn:
    inventory = pd.read_sql_query(
        "SELECT * FROM inventory", conn
    )
    records = pd.read_sql_query(
        "SELECT * FROM inspection_runs ORDER BY id DESC", conn
    )

if records.empty:
    st.warning("No inspection results available.")
    st.stop()

runs = pd.DataFrame([
    {
        "id": row.id,
        "created_at": row.created_at,
        **json.loads(row.details)
    }
    for row in records.itertuples()
])

found = runs["status"].isin([
    "CORRECT_LOCATION", "MISPLACED"
])

a, b, c, d = st.columns(4)

a.metric("Inspection missions", len(runs))
b.metric("Components located", int(found.sum()))
c.metric("Misplacements detected",
         int((runs.status == "MISPLACED").sum()))
d.metric("Returned home",
         int(runs.returned_home.sum()))

st.divider()

st.subheader("Inventory database")

st.dataframe(
    inventory,
    hide_index=True,
    use_container_width=True
)

st.subheader("Inspection history")

st.dataframe(
    runs[[
        "id", "component", "expected_rack", "actual_rack",
        "status", "strategy", "search_seconds",
        "search_distance_m", "returned_home"
    ]],
    hide_index=True,
    use_container_width=True
)

st.divider()

st.subheader("Mission inspection details")

selected_id = st.selectbox(
    "Select inspection",
    runs["id"].tolist(),
    format_func=lambda i: (
        f"Mission {i} | "
        f"{runs.loc[runs.id == i, 'status'].iloc[0]}"
    )
)

selected = runs.loc[runs.id == selected_id].iloc[0]

left, right = st.columns(2)

RACKS = {
    "rack_a": (-2.75, 2.4),
    "rack_b": (2.75, 2.4),
    "rack_c": (-2.75, -2.4),
    "rack_d": (2.75, -2.4)
}

VIEWPOINTS = {
    "rack_a": (-2.75, 0.75),
    "rack_b": (2.75, 0.75),
    "rack_c": (-2.75, -0.75),
    "rack_d": (2.75, -0.75)
}

with left:
    st.subheader("Warehouse overview")

    fig, ax = plt.subplots(figsize=(7, 5))

    ax.add_patch(Rectangle(
        (-6, -5), 12, 10,
        fill=False, edgecolor="gray", linewidth=2
    ))

    for rack, (x, y) in RACKS.items():
        color = "lightgray"

        if rack == selected.expected_rack:
            color = "orange"

        if rack == selected.actual_rack:
            color = "seagreen"

        ax.add_patch(Rectangle(
            (x - 1.7, y - 0.5),
            3.4, 1.0,
            facecolor=color,
            edgecolor="black"
        ))

        ax.text(x, y, rack.upper(),
                ha="center", va="center")

    points = [(0, 0)]

    for rack in selected.visited_racks:
        points.append(VIEWPOINTS[rack])

    if selected.returned_home:
        points.append((0, 0))

    xs, ys = zip(*points)

    ax.plot(xs, ys, "b--o", label="Inspection sequence")

    detection = selected.detection

    if isinstance(detection, dict):
        ax.scatter(
            detection["map_x"],
            detection["map_y"],
            c="red",
            s=100,
            label="Detected component"
        )

    ax.set_xlim(-6.5, 6.5)
    ax.set_ylim(-5.5, 5.5)
    ax.set_aspect("equal")
    ax.set_xlabel("X (m)")
    ax.set_ylabel("Y (m)")
    ax.grid(alpha=0.2)
    ax.legend(loc="lower center")

    st.pyplot(fig)
    plt.close(fig)

    st.caption(
        "Schematic inspection sequence, not the recorded robot trajectory."
    )

with right:
    st.subheader("Inspection result")

    if selected.status == "MISPLACED":
        st.warning("Misplaced component detected")
    elif selected.status == "CORRECT_LOCATION":
        st.success("Component correctly stored")
    else:
        st.info(selected.status)

    st.write("**Component:**", selected.component)
    st.write("**Expected:**", selected.expected_rack)
    st.write("**Actual:**", selected.actual_rack)
    st.write("**Search time:**", selected.search_seconds, "s")
    st.write("**Search distance:**", selected.search_distance_m, "m")

    if isinstance(selected.evidence, str):
        evidence = (ROOT / selected.evidence).resolve()

        if (
            evidence.is_relative_to(ROOT / "reports/evidence")
            and evidence.exists()
        ):
            st.image(str(evidence), caption="Inspection evidence")

st.divider()

st.subheader("Search strategy comparison")

matched = runs[
    (runs.status == "MISPLACED")
    & (runs.component == selected.component)
    & (runs.expected_rack == selected.expected_rack)
    & (runs.actual_rack == selected.actual_rack)
]

if matched.empty:
    st.info("Select a misplaced component mission to compare strategies.")
else:
    comparison = matched.groupby("strategy").agg(
        trials=("id", "count"),
        mean_search_seconds=("search_seconds", "mean"),
        mean_search_distance_m=("search_distance_m", "mean")
    )

    st.dataframe(comparison)

    c1, c2 = st.columns(2)

    with c1:
        st.caption("Mean search time (seconds)")
        st.bar_chart(comparison["mean_search_seconds"])

    with c2:
        st.caption("Mean search distance (metres)")
        st.bar_chart(comparison["mean_search_distance_m"])

st.caption(
    "Simulation prototype. Search duration uses wall-clock time; "
    "distance is estimated from wheel odometry."
)
