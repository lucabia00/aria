# aria

Monitor dell'aria di casa con schermo e-ink: CO₂, temperatura e umidità dentro e fuori.
Scheda LaskaKit ESPink v3.6 (ESP32-S3), sensori SCD41 e SHT45.

- **Prima installazione:** da un computer con Chrome o Edge, su https://lucabia00.github.io/aria/
- **Aggiornamenti:** sul monitor, 1 secondo sulla pagina principale e poi Update.

## Pubblicare una versione nuova

1. Modifica il programma in `monitor_aria/`.
2. Cambia `VERSIONE` in `monitor_aria/programma.cpp` e scrivi la novità in `novita.txt`, in inglese, al massimo 60 caratteri.
3. Con il push su `main` GitHub compila e pubblica. Se la compilazione non riesce resta la versione di prima.

Le password Wi-Fi si scelgono dal telefono e restano nel monitor. Non scriverle in `config.h`: qui è tutto pubblico.
