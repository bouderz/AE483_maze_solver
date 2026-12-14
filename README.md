# Appendix: Data and Code

Data and code were submitted as an attachment to this report and are available upon request. The data and code utilized throughout this project are also available through the project's GitHub repository. The submitted archive, `project_data_and_code.zip`, contains the firmware, client code, analysis notebooks, experimental data, and flight recordings utilized throughout the project. A `README.md` file is included to describe the contents of the archive and provide instructions for reproducing the results presented in this report.

## Firmware

| File | Description |
| --- | --- |
| `controller_ae483.c` | Contains the implementation of the custom controller and observer, the acquisition of Multi-ranger measurements, and the additional logging variables utilized during flight testing. |

## Client Code

| File | Description |
| --- | --- |
| `flight.py` | Utilized during preliminary flight testing to evaluate controller performance, position tracking, and yaw control. |
| `drone_maze_2.0.5.py` | Contains the implementation of the custom move command, obstacle avoidance algorithm, vertical obstacle detection, and integrated obstacle-course navigation algorithm. |
| `gains.json` | Contains the controller gains utilized during flight testing. |

The three successful obstacle-course flights were conducted with the custom controller enabled, the custom observer disabled, and motion capture disabled. The unsuccessful fourth flight was conducted with both the custom controller and custom observer enabled.

## Experimental Data

| File | Description |
| --- | --- |
| `Front.json`, `Back.json`, `Left.json`, `Right.json`, `Up.json`, and `Down.json` | Contain the stationary measurements obtained during directional range sensor verification utilizing the 3D-printed bracket. |
| `Run1.json`, `Run2.json`, and `Run3.json` | Contain the recorded flight data from the three successful obstacle-course flights. |
| `Run4.json` | Contains the recorded flight data from the unsuccessful flight utilizing the custom observer. |
| `AE483_Project_Terminal_Final.pdf` | Contains the terminal output recorded during flight testing, including the commanded movements, directional range measurements at navigation decision points, and the responses of the navigation algorithm. |

## Analysis Notebooks

| File | Description |
| --- | --- |
| `plottingRanger.ipynb` | Utilized to load, resample, and plot the directional range measurements obtained during sensor verification. |
| `transformation.ipynb` | Utilized to determine the average measured distances, calculate the differences between the measured and nominal distances, and investigate the application of measurement corrections. |
| `plots.ipynb` | Utilized to analyze the recorded flight data, calculate the performance measures presented in this report, and generate the corresponding figures. |
| `01-analysis.ipynb` | Contains the model derivation and linearization utilized during the attempted development of the custom observer. |
| `02-design.ipynb` | Contains the observability analysis, observer-gain selection, and offline testing utilized during the attempted development of the custom observer. |
| `03-test.ipynb` | Contains the flight-test procedures utilized to evaluate controller and observer performance. |

The notebooks `01-analysis.ipynb`, `02-design.ipynb`, and `03-test.ipynb` document the attempted development of the custom observer. The custom observer was unsuccessful during obstacle-course testing. The three successful flights utilized the default observer.

## Flight Recordings

| File | Description |
| --- | --- |
| `FlightTest1.MOV`, `FlightTest2.MOV`, and `FlightTestObserver.MOV` | Document the behavior of the drone during flight testing. |
| `Videos.ipynb` | Provides access to the flight recordings through Illinois MediaSpace. |

The uploaded flight recordings are available at:

- https://mediaspace.illinois.edu/media/t/1_642zd479
- https://mediaspace.illinois.edu/media/t/1_khv0qhjq
- https://mediaspace.illinois.edu/media/t/1_aeanfihu

## Loading the Data and Recordings

Open the notebooks in JupyterLab or VS Code using the AE483 Python environment. The notebooks require the project's `ae483` package and the Python libraries imported in their first cells. Keep the experimental data files at the paths specified in each notebook and run the cells in order.

The sensor-verification notebooks load `Front.json`, `Back.json`, `Left.json`, `Right.json`, `Up.json`, and `Down.json`. The notebook `plots.ipynb` analyzes the recorded obstacle-course flight data. Open `Videos.ipynb` and run the playback cells to view the uploaded recordings. Internet access and permission to view the MediaSpace recordings are required.

The custom-observer development notebooks reference `model.json` and earlier laboratory recordings. Those files are required to execute the corresponding cells and are separate from the final obstacle-course flight data. The flight scripts require a drone connection and issue flight commands when executed; a drone connection is not required to review the recorded data.
