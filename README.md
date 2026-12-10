# Autoware Command Panel

A small PyQt5 desktop app for launching Autoware and related ROS 2 commands from buttons instead of typing them in terminals. It can also record rosbags and send a Rough Goal to Autoware by clicking on an OpenStreetMap view.

## Requirements

- Ubuntu with ROS 2 and a built Autoware workspace
- Python 3
- An internet connection for the Rough Goal map and address search

Install the Python dependencies:

```bash
sudo apt install python3-pyqt5 python3-pyqt5.qtwebengine python3-pyqt5.qtwebchannel \
                 python3-pyproj python3-requests python3-yaml
```

## Quick start

```bash
git clone https://github.com/AnilSelcuk/autoware_gui.git
cd autoware_gui
source ~/your_autoware_ws/install/setup.bash   # use your own workspace path
python3 autoware_gui.py
```

Source the workspace **before** starting the GUI. The Planning Sim, Autoware, Record Bag and Rough Goal buttons use the environment the GUI was started from.

Then:

1. Click **+ Add Button**.
2. Choose a button type and a name, and fill in the remaining fields.
3. Click **Save**.
4. Click the new button to start its command. It turns red while running. Click it again to stop.

Use **✏** to edit a button, **✕** to delete it, and **⠿** to drag it.

## Button types

| Type | What it does | What you enter |
| --- | --- | --- |
| **Regular** | Runs any terminal command | Command, and optionally a workspace path |
| **Planning Sim** | Launches `planning_simulator.launch.xml` | Map folder name |
| **Autoware** | Launches `autoware.launch.xml` | Map folder name |
| **Record Bag** | Records a rosbag | Save path, bag name, topics |
| **Rough Goal Map** | Sends a goal by clicking on a map | Map folder name or absolute path |

### Regular

If you set a workspace path, the GUI runs:

```bash
cd <workspace> && source install/setup.bash && <command>
```

To start several commands with one button, put them in parentheses:

```bash
(ros2 launch pkg_a a.launch.py & sleep 5; ros2 launch pkg_b b.launch.py & wait)
```

Stopping the button stops all of them.

### Planning Sim and Autoware

Maps are read from `~/autoware_map/<map folder>/`. Use **Change Map** to switch maps.

The vehicle and sensor models are set to `pacifica_vehicle` and `pacifica_sensor_kit`. To use others, edit `CMD_TEMPLATES` at the top of `autoware_gui.py`.

### Record Bag

Start Autoware from an **Autoware** button first. A Planning Sim button does not count.

1. Set the folder with **Change Path** and the bag name with **Change Name**.
2. Optionally pick topics with **Topic Selection**. With none selected, all topics are recorded.
3. Click **Start**, then **Stop** when finished.

Use a new bag name for each recording, because `ros2 bag record` will not write to an existing folder.

### Rough Goal Map

> **Warning:** The goal is published as soon as you click the map or find an address. When connected to a real vehicle, make sure it is safe before clicking.

Start Autoware from an **Autoware** button first. A Planning Sim button does not count. The map folder must contain:

- `lanelet2_map.osm`
- `map_projector_info.yaml` with projector type `TransverseMercator` (MGRS is not supported)

Click a point or search for an address. The goal snaps to the nearest lane, faces that lane's direction of travel, and is published to `/rviz/routing/rough_goal`. If the nearest lane is more than 60 m away, the GUI asks for confirmation first.

## Good to know

- **Saved buttons:** Buttons are stored in `~/.autoware_gui_buttons.json`. Copy this file to move your setup to another computer.
- **Stop commands before changing buttons:** Adding, editing or deleting a button makes the GUI lose track of running commands. They keep running and must be stopped from a terminal.
- **Closing the GUI** stops the commands it is tracking.
- **Terminal Output** shows the commands being started and stopped, not what they print.

## Troubleshooting

| Problem | What to try |
| --- | --- |
| A button turns red but nothing opens | Run the command shown under Terminal Output in a terminal to see the error. Check that the workspace was sourced. |
| "Autoware Not Running" | Start Autoware from an **Autoware** button in this GUI. |
| `No module named 'PyQt5.QtWebEngineWidgets'` | Install the packages listed under Requirements. |
| "Map Not Found" or a missing map file | Check the folder name and that both required files are in it. |
| No topics in Topic Selection | Check that Autoware is running and the workspace was sourced before starting the GUI. |

## Files

| File | Purpose |
| --- | --- |
| `autoware_gui.py` | Main window and buttons |
| `map_picker_dialog.py` | Rough Goal map window |
| `map_geo.py` | Reads the lanelet2 map and finds the nearest lane |
| `rough_goal_publisher.py` | Publishes the goal to ROS 2 |
