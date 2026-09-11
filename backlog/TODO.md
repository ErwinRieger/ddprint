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
