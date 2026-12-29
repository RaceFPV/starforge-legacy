# RotorHazard checks

| Check | Needs | Covers |
| --- | --- | --- |
| `bash test/unit/run.sh` | g++ | The detection, the protocol, and the whole firmware on a simulated RX5808 board and a simulated C5. Runs on pull requests. |
| `test_rust_server_8seats.sh` | g++, an `rh-server` binary (`RH_SERVER=`), Python with `python-socketio` (`PYTHON_BIN=`) | The real server against an eight-seat node on a PTY. |
| `test_rotorhazard_integration.sh <port> [environment]` | a board, PlatformIO, pyserial | Builds, flashes, and checks the protocol on the board. Close RotorHazard first. |
| `mock_rotorhazard.py <port>` | pyserial | Only the last step of the one above. |

`test/host/pty_node.cpp` is the node on a PTY; `--single` makes it a single-seat
RX5808 board. It works with the mock and with a real server:

```bash
g++ -std=c++17 -Isrc -o /tmp/pty_node test/host/pty_node.cpp src/multipilot/seat_engine.cpp src/multipilot/rh_node.cpp -lutil
```

The StarForgeOS side of the UART link is tested from the other repository:
`StarForgeOS/test/compat/run.sh` and `StarForgeOS/test/web/run.sh` compile this
one's `src/multipilot`. Run both after changing `sf_link.*`, `rh_node.*` or
`seat_engine.*`.

If a board does not answer: the baud rate is 115200 on `esp32dev*` and does not
matter on native USB; nothing else may have the port open.
