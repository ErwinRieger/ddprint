# Backlog: Aufarbeitung von Release-, Dokumentations- und Test-Altlasten

Dieses Verzeichnis sammelt unfertige Veröffentlichungsunterlagen, Entwürfe und alte Dokumentationsstände zur strukturierten Aufarbeitung vor dem Open-Source Relaunch von **RheoPrint**.

---

## 📋 Aufgabenliste

### 1. `include-into-readme.txt`
- [ ] **Hardware-Notizen**: Hinweise zu Ender 5 (Creality Melzi / ATmega1284p) und Anycubic I3 Mega in `project-wiki/wiki/build_and_tooling.md` prüfen/ergänzen.
- [ ] **Baudraten-Logik**: Dokumentation von `baudRateLimit` (500k vs. 1M) im Wiki verifizieren.
- [ ] **Features & Screencasts**: Feature-Liste mit offiziellem `README.rst` abgleichen.
- [ ] **Experimentelle Funktionen**: Notizen zu OctoPrint-PTY-Server (`reprap_svr.py`) und `reconnect` ins Wiki übertragen.
- [ ] *Abschluss*: Datei nach Transfer löschen.

---

### 2. `readme.rst.old`
- [ ] **Diff-Prüfung**: Gegen aktuelles `README.rst` abgleichen (z.B. historische Links, Youtube-Playlists, Hackaday-Projekt).
- [ ] **Museum/Archiv**: Relevante historische Links in `project-wiki/wiki/museum/` sichern.
- [ ] *Abschluss*: Datei nach Abgleich löschen.

---

### 3. `publish/`
- [ ] **`readme-publish-and-todo.rst`**:
  - Video-Produktionsleitfaden (OBS Studio Settings, Multi-Cam Setup, LifeCam) ins Wiki übertragen (`project-wiki/wiki/video_production.md`).
  - `measure2` Feeder-Grip Hinweise ins Wiki (`project-wiki/wiki/flowrate_sensor.md`) übertragen.
- [ ] **`posts/`**: Entwürfe für Release-Ankündigungen (Foren, Reddit, Hackaday) prüfen und für RheoPrint adaptieren.
- [ ] **`asciinema/`**: Terminal-Recordings sichten; ggf. in Doku einbinden oder neu aufnehmen.
- [ ] **Messdaten & Kalibrierungen** (`calibrationData.*.py`, `testFeeder*.gnuplot`):
  - Bereinigen und bei Bedarf nach `examples/sensor_data/` oder `examples/calibration/` überführen.
- [ ] **Symlinks & Medien**:
  - Ungültigen Symlink `videos -> /mnt/disk3/erwin/ddprint_videos` bereinigen.
- [ ] *Abschluss*: Ordner auflösen und entfernen.

---

### 4. `examples/` (Relevanz & Tool-Verfügbarkeit)
- [ ] **Relevanz der Datensätze prüfen**:
  - `backlog/examples/calibration/`: `flowrateMeasurement.raw.json.2 / .3`, `flowrate.dat` (Hotend-Sprungantworten/Auto-Temp). Prüfen: Werden diese Daten noch für Unittests/Doku gebraucht oder obsolet?
  - `backlog/examples/sensor_data/`: `feeder_uniformity.csv` (1019 Messpunkte), `testFeederUniformity.gnuplot`. Prüfen: Relevanz für Feeder-Rundlauf-Diagnose noch gegeben?
  - `backlog/examples/s3d_profiles/`: Simplify3D-Profile (`*.fff`). Prüfen: Ist S3D noch Ziel-Slicer oder Ablösung durch moderne Slicer (Cura, PrusaSlicer, Orca)?
- [ ] **Verfügbarkeit & Zustand der Auswerte-Tools prüfen**:
  - `scripts/plot_flowrate.py`: Liest `flowrateMeasurement.raw.json.*` und berechnet Polynom-Fits. Auf Python 3 portiert – prüfen, ob im Host-Workflow noch aktiv oder durch andere Routinen ersetzt.
  - `scripts/fft_feeder_analysis.py`: Führt FFT-Analyse auf `feeder_uniformity.csv` aus. Auf Python 3 portiert – prüfen, ob als Wartungstool behalten werden soll.
  - `scripts/mergeCalibration.py`: Existierendes Tool in `scripts/`. Prüfen, ob kompatibel mit aktuellen Profilen.
  - Gnuplot-Skripte (`*.gnuplot`): Prüfen, ob noch genutzt oder komplett durch Matplotlib abgelöst.
- [ ] *Abschluss*: Veraltetes löschen; nur aktiv gepflegte Referenzen zurück nach `examples/` überführen.
