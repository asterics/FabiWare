<p align="center"><img src="images/logo_flipmouse.svg" alt="FLipMouse-Logo" width="45%"></p>

# FLipMouse – Anwendungsanleitung

<p align="center"><b>Finger- & Lippen-Maus</b><br>für Firmware-Version 4.0 · Dezember 2026</p>

<p align="center"><img src="images/photos/flipmouse.jpg" alt="FLipMouse mit Mundstück" width="80%"></p>

## Inhalt

<!-- toc -->

- [Einleitung](#einleitung)
  - [Neu in Version 4](#neu-in-version-4)
- [Sicherheitshinweise](#sicherheitshinweise)
- [Das Gerät](#das-gerät)
  - [Licht und Töne](#licht-und-töne)
- [Erste Schritte](#erste-schritte)
  - [1. Mundstück befestigen](#1-mundstück-befestigen)
  - [2. FLipMouse montieren](#2-flipmouse-montieren)
  - [3. Mit Computer oder Tablet verbinden](#3-mit-computer-oder-tablet-verbinden)
  - [4. Einstellungen anpassen](#4-einstellungen-anpassen)
- [Der Konfigurationsmanager](#der-konfigurationsmanager)
  - [Öffnen über USB](#öffnen-über-usb)
  - [Öffnen über WLAN](#öffnen-über-wlan)
  - [Titelleiste und Tabs](#titelleiste-und-tabs)
  - [Einrichtungs-Assistent](#einrichtungs-assistent)
- [Tab Stick-Config](#tab-stick-config)
- [Tab Saug-Puste-Steuerung](#tab-saug-puste-steuerung)
- [Tab Aktionen](#tab-aktionen)
  - [Aktion hinzufügen](#aktion-hinzufügen)
  - [Welche Aktion wird ausgeführt?](#welche-aktion-wird-ausgeführt)
  - [Maus-Aktionen](#maus-aktionen)
  - [Tastatur-Aktionen](#tastatur-aktionen)
  - [Joystick-Aktionen](#joystick-aktionen)
  - [Geräte-Aktionen](#geräte-aktionen)
  - [Infrarot-Aktionen](#infrarot-aktionen)
  - [Makros](#makros)
- [Tab Profile](#tab-profile)
  - [Sicherungen und Demo-Profile](#sicherungen-und-demo-profile)
  - [Profil-Testmodus](#profil-testmodus)
- [Tab Timings](#tab-timings)
- [Tab Allgemein](#tab-allgemein)
  - [Allgemeine Einstellungen](#allgemeine-einstellungen)
  - [Bluetooth-Geräte](#bluetooth-geräte)
  - [Joystick über Bluetooth](#joystick-über-bluetooth)
  - [WLAN-Zugang](#wlan-zugang)
  - [Gerätefunktionen und Aktualisierungen](#gerätefunktionen-und-aktualisierungen)
- [Tab Visualisierung](#tab-visualisierung)
- [Bluetooth verwenden](#bluetooth-verwenden)
  - [Neues Gerät koppeln](#neues-gerät-koppeln)
  - [Zwischen Geräten wechseln](#zwischen-geräten-wechseln)
  - [Handys und Tablets](#handys-und-tablets)
- [Fehlerbehebung](#fehlerbehebung)
- [Reinigung und Wartung](#reinigung-und-wartung)
  - [Hygiene und Risiken](#hygiene-und-risiken)
  - [Austausch des Speichelfilters](#austausch-des-speichelfilters)
  - [Desinfektion des Mundstücks](#desinfektion-des-mundstücks)
  - [Ersatzteile](#ersatzteile)
  - [Modifizieren des Mundstücks](#modifizieren-des-mundstücks)
- [Anhang](#anhang)
  - [Makrobefehle](#makrobefehle)
  - [Tastennamen](#tastennamen)
- [Kontakt](#kontakt)
  - [Haftungsausschluss](#haftungsausschluss)
  - [Danksagung](#danksagung)

<!-- /toc -->

## Einleitung

Die FLipMouse ist ein alternatives Eingabegerät für Menschen, die eine herkömmliche Maus oder Tastatur nicht verwenden können. Sie wird an der [Fachhochschule Technikum Wien](https://www.technikum-wien.at) entwickelt und von der [AsTeRICS Foundation](https://www.asterics-foundation.org) als Open Source Baukasten angeboten. Minimale Finger- oder Lippenbewegungen genügen, um den Mauszeiger, einen Joystick oder die Tasten der Tastatur zu steuern. Weitere Geräte können über Bluetooth oder Infrarot gesteuert werden.

Die FLipMouse verhält sich wie eine gewöhnliche Maus, Tastatur und ein Joystick. Die FLipMouse funktioniert mit Windows, macOS, Linux, Android, iOS und iPadOS, und es muss keine Software installiert werden. Alle Einstellungen werden mit dem **Konfigurationsmanager** vorgenommen, einer Webseite, die Sie in Ihrem Browser öffnen. Die Einstellungen werden im Gerät gespeichert, daher kann es danach an jedem Computer verwendet werden.

Designdateien, Software und [Bauanleitung](https://github.com/asterics/FLipMouse) sind als Open Source verfügbar. Viel Spaß beim Bauen und Benutzen Ihrer FLipMouse!

<p align="center"><img src="images/flip.svg" alt="Flip, der Grashüpfer" width="25%"></p>

### Neu in Version 4

- **Profile** ist der neue Name der bisherigen "Slots" (Speicherplätze). Sie können längere Namen haben (bis zu 40 Zeichen), umbenannt und verschoben werden.
- **Kombinationen:** Aktionen können durch einmaliges, mehrmaliges oder langes Drücken ausgelöst werden, durch Loslassen, und durch mehrere Eingaben nacheinander, z.B. "Starkes Ansaugen, dann Stick rauf".
- **Lernen durch Vormachen:** Zeigen Sie dem Gerät, welche Eingabe Sie verwenden möchten, und dem Computer, welche Aktion ausgeführt werden soll.
- Der **Einrichtungs-Assistent** misst, was für Sie angenehm ist, und berechnet passende Einstellungen.
- **WLAN-Zugang:** Der Konfigurationsmanager kann auf einem Tablet oder Handy geöffnet werden, ohne Kabel, App oder Internetverbindung.
- **Bluetooth-Geräte** können verwaltet werden: bevorzugte und gesperrte Geräte sowie Aktionen, um zwischen ihnen zu wechseln.
- **Töne** führen durch Kombinationen und langes Drücken.

Einstellungsdateien früherer Versionen können weiterhin verwendet werden, sie werden automatisch umgewandelt.

## Sicherheitshinweise

> **Achtung:** Bitte lesen Sie diese Hinweise sorgfältig, bevor Sie die FLipMouse verwenden. Abweichende Verwendung oder Missachtung kann zu Schäden und Verletzungen führen, für die die AsTeRICS Foundation nicht haftbar gemacht werden kann!

- Verwenden Sie das Gerät nicht, wenn unbeabsichtigte Bewegungen möglich sind (z.B. Spasmen, Epilepsie, Tourette-Syndrom).
- Verwenden Sie das Mundstück nicht gemeinsam mit anderen Personen. Bei einer Infektionskrankheit muss es in Abstimmung mit einem Arzt oder einer Ärztin regelmäßig ausgetauscht werden.
- Reinigen Sie das Mundstück alle 7 Tage, siehe [Reinigung und Wartung](#reinigung-und-wartung).
- Verwenden Sie das Gerät bei erhöhtem Speichelfluss nicht mit dem Mund, sondern mit einem Finger.
- Verwenden Sie das Gerät keinesfalls in Kombination mit Medizingeräten oder sicherheitsrelevanten Geräten.
- Verwenden Sie das Gerät ausschließlich mit Unterhaltungselektronik.
- Verwenden Sie das Gerät nicht in explosiven Umgebungen (z.B. Sauerstoff).

## Das Gerät

<p align="center"><img src="images/photos/flipmouse_mounted.jpg" alt="FLipMouse auf einem Montagearm" width="70%"><br><em>Abbildung 1: FLipMouse auf einem Montagearm</em></p>

Es gibt mehrere Möglichkeiten, die FLipMouse zu bedienen:

1. **Stick:** Berühren Sie das Mundstück mit den Lippen oder einem Finger und drücken Sie leicht nach oben, unten, links oder rechts. Der Stick bewegt sich dabei kaum, sehr geringe Kräfte reichen aus.
2. **Saugen und Pusten:** Erhöhen oder verringern Sie den Druck im Mundstück. Das Gerät unterscheidet zwischen leichtem und starkem Ansaugen und Pusten.
3. **Taster:** Ein Taster ist eingebaut, zwei externe Taster können angeschlossen werden.

| Teil | Position | Zweck |
|---|---|---|
| Mundstück / Stick | vorne | Steuerung mit Lippen oder Fingern, Saugen und Pusten |
| Farbiges Licht | vorne | zeigt das aktive Profil |
| Taster 1 | linke Seite | eingebauter Taster. Er schaltet auch den [WLAN-Zugang](#öffnen-über-wlan) ein und entfernt [Kopplungen](#bluetooth-geräte) |
| Buchsen für Taster 2 und 3 | linke und rechte Seite | 3,5-mm-Klinkenbuchsen für externe Taster |
| Infrarot-Empfänger | rechte Seite | nimmt Befehle von Fernbedienungen auf |
| Infrarot-Sender | Rückseite | sendet aufgenommene Befehle, z.B. an ein TV-Gerät |
| USB-Buchse (Micro-USB) | | Stromversorgung und Verbindung zum Computer |
| Montage-Adapter | | "Hot Shoe"-Adapter (3/8") für einen Manfrotto Magic Arm oder ähnliche Montagesysteme |

Wenn Stick und Saugen/Pusten getrennt verwendet werden sollen, kann ein Kunststoffschlauch an den Drucksensor angeschlossen werden: z.B. der Stick mit einem Finger und der Schlauch mit dem Mund. Mit einem weichen Gummiball am Ende des Schlauchs entsteht ein Kissenschalter: Drücken auf den Ball wirkt wie Pusten.

### Licht und Töne

| Signal | Bedeutung |
|---|---|
| Licht leuchtet gleichmäßig | Farbe des aktiven Profils, sie kann im Tab [Profile](#tab-profile) gewählt werden |
| Licht pulsiert langsam | das aktive Profil verwendet Bluetooth, aber es ist kein Gerät verbunden |
| Licht blinkt weiß | der Stick wird kalibriert, bitte nicht berühren |
| Drei ansteigende Töne | das Gerät wurde eingeschaltet |
| Ein Ton oder mehrere gleiche Töne | ein anderes Profil wurde aktiviert. Die Höhe (und Anzahl) der Töne zeigt, welches |
| Tiefer Ton | die Kalibrierung wurde gestartet |
| Zwei ansteigende / zwei abfallende Töne | der WLAN-Zugang wurde ein- / ausgeschaltet |

Welche Töne verwendet werden, können Sie im Tab [Allgemein](#tab-allgemein) wählen.

<!-- same page -->
## Erste Schritte

### 1. Mundstück befestigen

Stecken Sie das transparente Acrylglasrohr auf den vorderen Anschluss (Luer-Lock-Adapter) und drehen Sie es im Uhrzeigersinn, bis es gut sitzt. Bitte nicht zu stark drehen, das könnte den Adapter beschädigen.

### 2. FLipMouse montieren

Verwenden Sie einen Montagearm, der auf den 3/8"-Adapter passt, z.B. den [Manfrotto Magic Arm](https://www.manfrotto.com/global/magic-photo-arm-smart-centre-lever-and-flexible-extension-143n/) oder den [Manfrotto Gelenkarm](https://www.manfrotto.com/global/single-arm-2-section-196ab-2/) mit einer [Super Clamp](https://www.manfrotto.com/global/super-photo-clamp-without-stud-aluminium-035/).

<p align="center"><img src="images/photos/flipmouse_mouth.jpg" alt="Verwendung der FLipMouse mit den Lippen" width="60%"><br><em>Abbildung 2: Verwendung der FLipMouse mit den Lippen</em></p>

**Mit dem Mund:** Der Kopf sollte sich in einer bequemen Position befinden. Das Mundstück sollte die Lippen nur leicht berühren. Nehmen Sie es nicht weiter in den Mund, das könnte unangenehm sein und erschwert seitliche Bewegungen.

<p align="center"><img src="images/photos/flipmouse_finger.jpg" alt="Verwendung der FLipMouse mit einem Finger und externen Tastern" width="48%"><br><em>Abbildung 3: Verwendung der FLipMouse mit einem Finger und externen Tastern</em></p>

**Mit einem Finger:** Montieren Sie das Gerät so, dass die Hand ruht und der Finger oder Daumen den Stick ohne Anstrengung berühren kann. Externe Taster können an jeder geeigneten Stelle angebracht werden, z.B. an den Beinen, Zehen oder Schultern.

Wenn die FLipMouse nicht aufrecht montiert ist, passen Sie die Richtungen mit **Nach rechts drehen**, **X spiegeln** und **Y spiegeln** im Tab [Stick-Config](#tab-stick-config) an.

### 3. Mit Computer oder Tablet verbinden

**USB-Kabel:** Verbinden Sie die FLipMouse mit einem Micro-USB-Kabel (Datenkabel, kein reines Ladekabel) mit dem Computer. Nach dem Anschließen wird der Stick etwa 2 Sekunden lang kalibriert. Bitte berühren Sie das Mundstück in dieser Zeit nicht. Seien Sie vorsichtig mit dem Stecker, starke Kräfte können die Buchse beschädigen.

**Android-Geräte mit USB:** Viele Handys und Tablets unterstützen "USB OTG" (on the go). Verwenden Sie einen passenden Adapter zwischen USB-Kabel und Handy. Sobald die FLipMouse benutzt wird, erscheint ein Mauszeiger.

<p align="center"><img src="images/photos/usb_otg.jpg" alt="Verbindung mit einem Handy oder Tablet über einen OTG-Adapter (frühere Version der FLipMouse)" width="58%"><br><em>Abbildung 4: Verbindung mit einem Handy oder Tablet über einen OTG-Adapter (frühere Version der FLipMouse)</em></p>

**Bluetooth:** Es ist kein Kabel zum Computer, Handy oder Tablet notwendig. Die FLipMouse benötigt aber eine Stromversorgung, z.B. ein USB-Netzteil oder eine Powerbank. Siehe [Bluetooth verwenden](#bluetooth-verwenden).

### 4. Einstellungen anpassen

1. Öffnen Sie den [Konfigurationsmanager](#der-konfigurationsmanager).
2. Starten Sie den [Einrichtungs-Assistenten](#einrichtungs-assistent). Er findet passende Werte für Stick, Saugen, Pusten und Taster.
3. Weisen Sie Ihren Eingaben im Tab [Aktionen](#tab-aktionen) Aktionen zu.
4. Legen Sie bei Bedarf weitere [Profile](#tab-profile) an, z.B. eines für den Computer und ein anderes für das Tablet.

<!-- same page -->
## Der Konfigurationsmanager

Der Konfigurationsmanager ist eine Webseite. Es gibt zwei Möglichkeiten, ihn zu öffnen: an einem Computer über das USB-Kabel oder an jedem Gerät über WLAN.

### Öffnen über USB

Sie benötigen einen Computer mit Windows, macOS oder Linux und einen der Browser **Chrome, Chromium oder Edge**. Andere Browser können möglicherweise keine Verbindung mit USB-Geräten herstellen.

1. Verbinden Sie die FLipMouse über das USB-Kabel mit dem Computer.
2. Öffnen Sie im Browser die Seite **[flipmouse.asterics.eu](https://flipmouse.asterics.eu)**.
3. Klicken Sie auf **Verbinden zu FLipMouse (über USB angeschlossen)**.
4. Wählen Sie in der Liste den Eintrag Ihres Geräts, z.B. "COM4", und bestätigen Sie mit **Verbinden**. Die Liste zeigt nur passende Geräte. Wenn sie leer ist, siehe [Fehlerbehebung](#fehlerbehebung).

<p align="center"><img src="images/fm/de/start.png" alt="Startseite des Konfigurationsmanagers" width="55%"><br><em>Abbildung 5: Startseite des Konfigurationsmanagers</em></p>

**Test-Modus ohne FLipMouse verwenden** öffnet den Konfigurationsmanager mit einem simulierten Gerät. So können Sie alle Funktionen kennenlernen.

### Öffnen über WLAN

Das funktioniert auch auf Tablets und Handys, mit allen gängigen Browsern. Die FLipMouse erzeugt dafür ein eigenes WLAN, eine Internetverbindung ist nicht notwendig. Das Bluetooth-Modul der FLipMouse benötigt dafür die Firmware-Version 0.5.0 oder höher, siehe [Aktualisierungen](#gerätefunktionen-und-aktualisierungen).

1. **WLAN einschalten:** Halten Sie Taster 1 gedrückt, während Sie die FLipMouse an die Stromversorgung anschließen, bis zwei ansteigende Töne zu hören sind. Alternativ verwenden Sie die Schaltfläche im Tab [Allgemein](#wlan-zugang) oder eine [Aktion](#geräte-aktionen).
2. **Verbinden** Sie Tablet, Handy oder Computer mit dem WLAN `FM3-XXXX` (XXXX sind 4 Zeichen, die bei jedem Gerät anders sind). Es gibt kein Passwort. Schalten Sie am Handy davor die mobilen Daten aus.
3. Der Konfigurationsmanager **öffnet sich** nach einigen Sekunden **automatisch**. Falls nicht, öffnen Sie in einem Browser die Adresse `http://10.1.1.1`. Wenn das Handy vor der fehlenden Internetverbindung warnt, bleiben Sie verbunden.
4. **Wenn Sie fertig sind**, drücken Sie rechts oben die Schaltfläche zum Trennen (siehe unten) und bestätigen Sie die Frage. Dadurch wird das WLAN von der FLipMouse ausgeschaltet.

<p align="center"><img src="images/fm/de/phone_actions.png" alt="Konfigurationsmanager auf einem Handy. Die Tabs befinden sich im Menü" width="27%"> <img src="images/fm/de/phone_menu.png" alt="Konfigurationsmanager auf einem Handy. Die Tabs befinden sich im Menü" width="27%"><br><em>Abbildung 6: Konfigurationsmanager auf einem Handy. Die Tabs befinden sich im Menü</em></p>

> **Achtung:** Das WLAN hat kein Passwort. Solange es aktiv ist, kann jeder in der Nähe eine Verbindung herstellen und die Einstellungen ändern. Schalten Sie es daher nur ein, wenn Sie es brauchen. Es kann immer nur ein Gerät verbunden sein. Wenn der Konfigurationsmanager 10 Minuten lang nicht verwendet wird, schaltet sich das WLAN automatisch aus.

Diese Funktionen gibt es nur über USB oder mit Internetverbindung: Aktualisieren der Firmware, Demo-Profile und diese Anleitung.

### Titelleiste und Tabs

<p align="center"><img src="images/fm/de/titlebar.png" alt="Titelleiste und Tabs" width="100%"><br><em>Abbildung 7: Titelleiste und Tabs</em></p>

- **Aktives Profil:** zeigt, welches Profil aktiv ist, und ermöglicht den Wechsel zu einem anderen. Die Einstellungen in den Tabs gehören zu diesem Profil, außer es steht dabei, dass sie für alle Profile gelten. Das farbige Quadrat zeigt die Farbe des Profils, ein Bluetooth-Symbol erscheint, wenn es Bluetooth verwendet.
- **Verbindungsstatus** und rechts daneben die **Schaltfläche zum Trennen** der Verbindung.
- **Tabs (Reiter):** Es werden nur jene angezeigt, die zu Ihrem Gerät passen.
- Kleine Schaltflächen mit einem **Fragezeichen** erklären einzelne Einstellungen.

**Änderungen werden sofort übernommen und gespeichert.** Eine Schaltfläche zum Speichern gibt es nur in Dialogen und im [Profil-Testmodus](#profil-testmodus). Die Einstellungen bleiben auch nach dem Ausschalten erhalten.

### Einrichtungs-Assistent

Der Assistent misst, was für Sie angenehm ist, und schlägt passende Einstellungen vor. Starten Sie ihn mit **Assistent: passende Einstellungen finden** in den Tabs Stick-Config, Saug-Puste-Steuerung oder Timings.

1. Wählen Sie, was Sie einrichten möchten, und klicken Sie auf **Starten**.
2. Folgen Sie den Anweisungen: z.B. Stick entspannt halten, leicht ansaugen, stark ansaugen, Stick in alle Richtungen bewegen, einen Taster wie gewohnt drücken, zweimal drücken. Jeder Schritt wird mehrmals wiederholt, die Kreise zeigen, wie oft. Wenn ein Schritt nicht möglich ist, verwenden Sie **Schritt überspringen**. Ohne Eingabe setzt der Assistent automatisch fort.
3. Das Ergebnis zeigt die bisherigen und die neuen Werte. Sie sind **bereits aktiv und können ausprobiert werden**. Wenn Sie nicht innerhalb einer Minute speichern, werden die bisherigen Werte wiederhergestellt.
4. **Speichern** behält die neuen Einstellungen, auf Wunsch auch für alle anderen Profile. **Nochmals messen** beginnt von vorne.

<p align="center"><img src="images/fm/de/wizard_step.png" alt="Ein Schritt des Assistenten: zwei von drei Eingaben wurden erkannt" width="58%"><br><em>Abbildung 8: Ein Schritt des Assistenten: zwei von drei Eingaben wurden erkannt</em></p>

<p align="center"><img src="images/fm/de/wizard_result.png" alt="Ergebnis: bisherige und neue Einstellungen" width="64%"><br><em>Abbildung 9: Ergebnis: bisherige und neue Einstellungen</em></p>

Während der Messung führt das Gerät keine Aktionen aus.

## Tab Stick-Config

Dieser Tab legt fest, wofür der Stick verwendet wird und wie er reagiert. Die Einstellungen gehören zum aktiven Profil.

<p align="center"><img src="images/fm/de/stick.png" alt="Tab Stick-Config: Der rote Punkt zeigt die aktuelle Position des Sticks" width="90%"><br><em>Abbildung 10: Tab Stick-Config: Der rote Punkt zeigt die aktuelle Position des Sticks</em></p>

**Verwende Stick für:**

| Option | Bedeutung |
|---|---|
| Mausbewegung | der Stick bewegt den Mauszeiger |
| Alternative Aktionen | jede Richtung kann eine beliebige Aktion ausführen, z.B. Pfeiltasten. Zugewiesen werden sie im Tab [Aktionen](#tab-aktionen) |
| Joystick 1, 2, 3 | der Stick steuert den ersten, zweiten oder dritten Stick eines Gamepads, z.B. für Spiele |

**Deadzone:** Kleine Bewegungen innerhalb dieses Bereichs (blaue Fläche) werden ignoriert. Erhöhen Sie den Wert, wenn sich der Mauszeiger unbeabsichtigt bewegt, und verringern Sie ihn, wenn Sie zu viel Kraft brauchen. Mit der Schaltfläche über dem Regler können Sie getrennte Werte für horizontal und vertikal einstellen.

**Montageposition:** Wenn das Gerät nicht aufrecht montiert ist, passen Sie die Richtungen an: **Nach rechts drehen** (mit jedem Klick 90 Grad), **X spiegeln** (vertauscht links und rechts) und **Y spiegeln** (vertauscht oben und unten).

**Geschwindigkeits-Voreinstellungen:** Wählen Sie *langsam*, *mittel* oder *schnell*, oder stellen Sie die Werte mit **Weitere Einstellungen anzeigen** selbst ein:

<p align="center"><img src="images/fm/de/stick_more.png" alt="Weitere Einstellungen für die Geschwindigkeit" width="85%"><br><em>Abbildung 11: Weitere Einstellungen für die Geschwindigkeit</em></p>

- **Sensitivität:** wie stark der Mauszeiger auf die Kraft reagiert.
- **Maximale Geschwindigkeit:** Schneller wird der Mauszeiger nicht.
- **Beschleunigung:** wie rasch der Mauszeiger schneller wird. Niedrige Werte ermöglichen genaues Positionieren.

**Kalibrieren** legt die aktuelle Position als Mittelposition fest. Berühren Sie den Stick dabei nicht. Das ist auch während der Verwendung möglich, mit der Aktion *Stick-Mittelposition kalibrieren*. **Zurücksetzen** setzt die angezeigten Maximalwerte zurück.

Die Schaltflächen ganz unten übertragen Geschwindigkeit und Deadzone, die Verwendung des Sticks oder die Montageposition auf alle anderen Profile.

## Tab Saug-Puste-Steuerung

Dieser Tab legt fest, wie stark Sie ansaugen oder pusten müssen. Die Einstellungen gehören zum aktiven Profil, die Aktionen werden im Tab [Aktionen](#tab-aktionen) zugewiesen.

<p align="center"><img src="images/fm/de/sippuff.png" alt="Tab Saug-Puste-Steuerung mit dem aktuellen Druck" width="90%"><br><em>Abbildung 12: Tab Saug-Puste-Steuerung mit dem aktuellen Druck</em></p>

Der Balken in der Mitte zeigt den aktuellen Druck. Ohne Saugen oder Pusten liegt der Wert bei etwa 512. Ansaugen verringert ihn, Pusten erhöht ihn. Die gepunkteten Linien zeigen den niedrigsten und höchsten erreichten Wert.

- **Schwellenwert Saugen** und **Schwellenwert Pusten:** Die Eingabe wird erkannt, sobald der Druck diesen Wert überschreitet (beim Saugen: unterschreitet). Je näher der Schwellenwert bei 512 liegt, desto weniger Kraft ist nötig. Liegt er zu nahe, können Eingaben unbeabsichtigt erkannt werden.
- **Schwellenwert Saugen stark** und **Schwellenwert Pusten stark:** für zusätzliche Aktionen mit mehr Kraft. Starkes Ansaugen oder Pusten löst die Aktion für das leichte nicht aus.

Starkes Ansaugen und Pusten kann mit anderen Eingaben kombiniert werden, z.B. "Starkes Ansaugen, dann Stick rauf". So genügen wenige Eingaben für viele Aktionen.

**Konfiguration auf alle Profile anwenden** verwendet die Schwellenwerte für alle Profile, **Alle Schwellenwerte zurücksetzen** stellt die Standardwerte wieder her.

## Tab Aktionen

Dieser Tab zeigt, was das Gerät macht: links die Eingabe ("wenn …"), rechts die Aktion.

<p align="center"><img src="images/fm/de/actions.png" alt="Tab Aktionen: Liste aller Aktionen des Profils" width="90%"><br><em>Abbildung 13: Tab Aktionen: Liste aller Aktionen des Profils</em></p>

- Klicken Sie auf einen Eintrag, um ihn zu ändern. Der Mistkübel löscht ihn.
- **Noch nicht verwendet** zeigt Eingaben ohne Aktion. Klicken Sie auf eine davon, um ihr eine Aktion zuzuweisen.
- Eine Uhr mit einer Erklärung bedeutet, dass eine Aktion mit kurzer Verzögerung ausgeführt wird. Der Grund ist eine andere Aktion, die mit derselben Eingabe beginnt, siehe [Welche Aktion wird ausgeführt?](#welche-aktion-wird-ausgeführt)
- **Alle Profile** zeigt die Aktionen aller Profile untereinander.
- Ein Eintrag leuchtet auf, wenn seine Aktion ausgeführt wird.

### Aktion hinzufügen

Klicken Sie auf **Aktion hinzufügen**. Der Dialog hat zwei Teile: **1. Wenn …** und **2. … mache das**.

**1. Wenn …** – Der Dialog wartet auf Ihre Eingabe. Machen Sie sie einfach am Gerät vor: einen Taster drücken, zweimal drücken, halten, oder mehrere Eingaben nacheinander. Das Gerät führt währenddessen keine Aktionen aus.

<p align="center"><img src="images/fm/de/action_detect.png" alt="Teil 1: Zeigen Sie dem Gerät, welche Eingabe Sie verwenden möchten" width="70%"><br><em>Abbildung 14: Teil 1: Zeigen Sie dem Gerät, welche Eingabe Sie verwenden möchten</em></p>

Wenn Sie die Eingabe lieber auswählen möchten, klicken Sie auf **Auto-Lernmodus beenden**. Dann können Sie die Eingabe wählen und wie sie verwendet wird:

| Art der Eingabe | Bedeutung |
|---|---|
| drücken | die Eingabe wird einmal verwendet |
| zweimal drücken, … 5 mal drücken | mehrmals schnell hintereinander |
| lang drücken | die Eingabe wird gehalten. Die Zeit wird im Tab [Timings](#tab-timings) eingestellt, oder eigens für diese Aktion |
| loslassen | die Eingabe endet |

Mit **Danach weitere Eingabe (Kombination)** können Sie weitere Schritte hinzufügen, insgesamt bis zu 5.

<p align="center"><img src="images/fm/de/action_when.png" alt="Eine Kombination aus zwei Eingaben" width="70%"><br><em>Abbildung 15: Eine Kombination aus zwei Eingaben</em></p>

**2. … mache das** – Es gibt zwei Möglichkeiten, die Aktion zu wählen:

- **Aktion lernen:** Machen Sie die Aktion mit Tastatur, Maus oder Gamepad vor: Drücken Sie z.B. die Taste, die die FLipMouse später drücken soll, oder tippen Sie einen Text. Halten Sie die Taste länger, wenn sie so lange gehalten werden soll wie die Eingabe.
- **Aktion auswählen:** Wählen Sie die Aktion aus der Liste. Die Schaltflächen darüber beschränken die Liste auf eine Kategorie.

<p align="center"><img src="images/fm/de/action_keyboard.png" alt="Teil 2: Aktion &quot;Taste(n) drücken&quot; mit den Tasten Strg und C" width="70%"><br><em>Abbildung 16: Teil 2: Aktion "Taste(n) drücken" mit den Tasten Strg und C</em></p>

**Speichern** speichert die Aktion im aktuellen Profil, **Für alle Profile speichern** in allen Profilen. Ein Profil kann bis zu 48 Aktionen enthalten.

### Welche Aktion wird ausgeführt?

- Wenn keine andere Aktion mit derselben Eingabe beginnt, wird die Aktion sofort ausgeführt.
- Gibt es auch eine Kombination, wartet das Gerät kurz, ob sie fortgesetzt wird. Erst danach wird die Aktion für die einzelne Eingabe ausgeführt. Wird die Kombination vollständig eingegeben, wird nur deren Aktion ausgeführt.
- Gibt es auch eine Aktion für langes Drücken, wird die Aktion für kurzes Drücken beim Loslassen ausgeführt.
- Aktionen zum Halten dauern so lange, wie die letzte Eingabe aktiv ist, z.B. solange Sie den Taster drücken.

> **Tipp:** Wenn Verzögerungen stören, verwenden Sie verschiedene Taster statt Kombinationen, oder verkürzen Sie die Zeiten im Tab [Timings](#tab-timings).

Die Richtungen des Sticks können immer für Aktionen verwendet werden, wenn der Stick für *Alternative Aktionen* verwendet wird. In allen anderen Betriebsarten bewegt er den Mauszeiger oder einen Joystick, und seine Richtungen können nur nach einer anderen Eingabe verwendet werden, z.B. "Starkes Ansaugen, dann Stick rauf". Der Mauszeiger bewegt sich währenddessen nicht.

### Maus-Aktionen

| Aktion | Erklärung |
|---|---|
| Linke / rechte / mittlere Maustaste halten | gedrückt, solange die Eingabe dauert, z.B. zum Ziehen von Objekten |
| Klick linke / rechte / mittlere Maustaste | kurzer Klick |
| Doppelklick linke Maustaste | |
| Drücken oder Loslassen der Maustaste (umschalten) | wechselt jedes Mal den Zustand: gedrückt – losgelassen. Nützlich zum Ziehen, ohne halten zu müssen |
| Nach oben / unten scrollen | dreht das Mausrad |
| Maus horizontal bewegen (x-Achse) | die Zahl ist die Geschwindigkeit: positive Werte bewegen nach rechts, negative nach links |
| Maus vertikal bewegen (y-Achse) | positive Werte bewegen nach unten, negative nach oben |

Die Bewegung wird schneller, solange die Eingabe gehalten wird, und endet mit ihr.

### Tastatur-Aktionen

| Aktion | Erklärung |
|---|---|
| Taste(n) halten | gedrückt, solange die Eingabe dauert, z.B. für Spiele |
| Taste(n) drücken + wieder loslassen | kurz gedrückt, z.B. für Tastenkombinationen wie Strg+C |
| Taste(n) drücken oder auslassen (umschalten) | wechselt jedes Mal den Zustand |
| Schreibe Wort | schreibt einen Text |

Mehrere Tasten können kombiniert werden. Alle Tastennamen finden Sie im [Anhang](#tastennamen). Bitte wählen Sie im Tab [Allgemein](#tab-allgemein) das Tastaturlayout Ihres Computers, sonst können falsche Zeichen erscheinen.

### Joystick-Aktionen

Die FLipMouse verhält sich wie ein Gamepad mit 3 Sticks (6 Achsen), Buttons und einem Steuerkreuz (Hat).

| Aktion | Erklärung |
|---|---|
| Joystick 1 / 2 / 3 x-Achse oder y-Achse setzen | Wert von 0 bis 1023, die mittlere Position ist 512 |
| Joystick-Button halten | Nummer des Buttons, gedrückt, solange die Eingabe dauert |
| Joystick Hat-Position setzen | Winkel: 0 = oben, 90 = rechts, 180 = unten, 270 = links, auch Werte dazwischen in 45er-Schritten. -1 = mittlere Position |

Spiele und Programme müssen Joysticks unterstützen. Unter Windows können Sie Joysticks mit dem Programm `joy.cpl` testen. Zur Verwendung über Bluetooth muss der Joystick zuerst [eingeschaltet](#joystick-über-bluetooth) werden.

### Geräte-Aktionen

| Aktion | Erklärung |
|---|---|
| Nächstes Profil laden | aktiviert das nächste [Profil](#tab-profile), nach dem letzten folgt das erste |
| Profil per Name laden | aktiviert ein bestimmtes Profil |
| Nächstes Bluetooth-Gerät aktivieren | wechselt zwischen [Bluetooth-Geräten](#bluetooth-geräte), z.B. vom Computer zum Tablet |
| Bluetooth-Gerät per Name aktivieren | aktiviert ein bestimmtes Bluetooth-Gerät |
| Zugang zur Konfiguration über WLAN ein/aus | siehe [Öffnen über WLAN](#öffnen-über-wlan) |
| Stick-Mittelposition kalibrieren | nützlich, wenn sich der Mauszeiger bewegt, ohne dass der Stick berührt wird |
| Keine Funktion (leer) | |

### Infrarot-Aktionen

Die FLipMouse kann Befehle von Infrarot-Fernbedienungen lernen und senden, z.B. an ein TV-Gerät.

<p align="center"><img src="images/fm/de/action_infrared.png" alt="Infrarot-Kommandos aufnehmen und auswählen" width="66%"><br><em>Abbildung 17: Infrarot-Kommandos aufnehmen und auswählen</em></p>

1. Wählen Sie die Kategorie **Infrarot** und öffnen Sie **IR-Kommandos aufnehmen oder löschen**.
2. Geben Sie einen Namen ein, z.B. "lauter", und klicken Sie auf **Aufnahme**.
3. Richten Sie die Fernbedienung auf den Infrarot-Empfänger von der FLipMouse und drücken Sie die gewünschte Taste.
4. Wählen Sie das neue Kommando als Aktion. **Infrarot-Kommando abspielen** sendet es einmal, **Infrarot-Kommando halten** so lange, wie die Eingabe dauert.

Die Kommandos sind in allen Profilen verfügbar.

### Makros

Ein Makro führt mehrere Befehle nacheinander aus. Wählen Sie die Kategorie **Makro** und fügen Sie Befehle mit der Liste hinzu, oder schreiben Sie sie selbst, getrennt durch Strichpunkte. Die Eingabehilfe zeigt, ob jeder Befehl korrekt ist. Alle Befehle sind im [Anhang](#makrobefehle) aufgelistet.

<p align="center"><img src="images/fm/de/action_macro.png" alt="Ein Makro: klicken, eine halbe Sekunde warten, &quot;Hallo!&quot; schreiben und die Eingabetaste drücken" width="66%"><br><em>Abbildung 18: Ein Makro: klicken, eine halbe Sekunde warten, "Hallo!" schreiben und die Eingabetaste drücken</em></p>

<!-- same page -->
## Tab Profile

Ein Profil enthält alle Aktionen und die meisten Einstellungen, z.B. "Maus", "Tastatur" und "Tablet". Im Gerät können bis zu 10 Profile gespeichert werden. Zwischen ihnen können Sie während der Verwendung wechseln, mit den Aktionen *Nächstes Profil laden* und *Profil per Name laden*. Nach dem Einschalten ist das erste Profil aktiv.

<p align="center"><img src="images/fm/de/profiles.png" alt="Liste der Profile" width="90%"><br><em>Abbildung 19: Liste der Profile</em></p>

- **Name:** Klicken Sie auf einen Namen, um das Profil zu aktivieren.
- **Farbe:** Das Licht von der FLipMouse hat diese Farbe, solange das Profil aktiv ist.
- **Verbindung:** Die Schaltfläche mit dem Pfeil wechselt zwischen **USB** und **BT** (Bluetooth). Damit legen Sie fest, wohin Maus- und Tastaturaktionen gesendet werden.
- **Aktionen:** Der Pfeil verschiebt ein Profil nach oben, der Stift benennt es um, der Mistkübel löscht es. Das Gerät aktiviert die Profile in der Reihenfolge der Liste.

**Neues Profil hinzufügen:** Geben Sie einen Namen ein und klicken Sie auf **Profil anlegen**. Das aktive Profil wird dupliziert, danach können Sie die Kopie verändern. Namen können bis zu 40 Zeichen lang sein.

### Sicherungen und Demo-Profile

<p align="center"><img src="images/fm/de/profiles_backup.png" alt="Sicherungen und Demo-Profile" width="85%"><br><em>Abbildung 20: Sicherungen und Demo-Profile</em></p>

**Sicherung herunterladen** speichert alle Profile in einer Datei auf Ihrem Computer (Endung: `.set`). Der Browser legt sie in seinem Download-Ordner ab. Verschieben Sie sie in einen anderen Ordner, damit Sie sie wiederfinden.

**Datei auswählen** liest eine solche Datei. Danach gibt es zwei Möglichkeiten:

- **Alle Profile hochladen und ersetzen:** Alle Profile im Gerät werden gelöscht und ersetzt.
- **Zeige erweiterte Optionen:** Wählen Sie einzelne Profile, die zu den vorhandenen hinzugefügt werden.

Sicherungen sind auch nützlich, um Einstellungen auf ein anderes Gerät zu übertragen oder für verschiedene Personen aufzubewahren.

**Demo-Profile** sind Beispiele, die zeigen, was möglich ist. Wählen Sie eines aus, um die Beschreibung zu sehen. **Demo-Profile anwenden** ersetzt alle Profile im Gerät, bitte erstellen Sie daher davor eine Sicherung.

### Profil-Testmodus

Dieser Modus ist nützlich, wenn Sie den Konfigurationsmanager mit der FLipMouse selbst bedienen: Eine unpassende Einstellung könnte es unmöglich machen, sie wieder zu korrigieren. Im Testmodus werden Änderungen nicht sofort übernommen.

<p align="center"><img src="images/fm/de/testmode.png" alt="Einstellungen des Profil-Testmodus" width="80%"><br><em>Abbildung 21: Einstellungen des Profil-Testmodus</em></p>

<p align="center"><img src="images/fm/de/testmode_bar.png" alt="Leiste am unteren Rand der Seite, solange der Testmodus aktiv ist" width="90%"><br><em>Abbildung 22: Leiste am unteren Rand der Seite, solange der Testmodus aktiv ist</em></p>

1. Schalten Sie **Profil-Testmodus aktivieren** ein. Am unteren Rand der Seite erscheint eine Leiste.
2. Ändern Sie die Einstellungen.
3. Klicken Sie auf **Aktuelles Profil testen**. Der Test startet nach einem Countdown, sodass Sie zu einem anderen Programm wechseln können, z.B. zu einem Spiel.
4. Nach Ablauf der Test-Dauer sind wieder die bisherigen Einstellungen aktiv. Wenn Sie zufrieden waren, klicken Sie auf **Aktuelles Profil speichern**. Andernfalls ändern Sie die Einstellungen nochmals oder klicken Sie auf **Profil zurücksetzen**.

Countdown und Test-Dauer können geändert werden (Standard: 10 und 90 Sekunden).

<!-- same page -->
## Tab Timings

Diese Zeiten gelten für alle Profile. Der [Einrichtungs-Assistent](#einrichtungs-assistent) kann passende Werte finden.

<p align="center"><img src="images/fm/de/timings.png" alt="Tab Timings" width="90%"><br><em>Abbildung 23: Tab Timings</em></p>

| Einstellung | Bedeutung | Standard |
|---|---|---|
| Langes Drücken | eine Eingabe ist "lang", wenn sie mindestens so lange gehalten wird | 1000&nbsp;ms |
| Mehrfaches Drücken | maximale Pause zwischen zweimaligem oder dreimaligem Drücken. Höhere Werte erleichtern die Eingabe, aber Aktionen für einmaliges Drücken werden langsamer | 400&nbsp;ms |
| Kombinationen | Zeit, um eine Kombination mit der nächsten Eingabe fortzusetzen | 750&nbsp;ms |
| Zeit für Auto-Dwell-Klick | Klicken ohne Tastendruck: Ein Linksklick wird ausgeführt, wenn der Mauszeiger bewegt wurde und danach so lange stillsteht. 0 = ausgeschaltet | 0&nbsp;ms |

1000 ms (Millisekunden) sind 1 Sekunde.

## Tab Allgemein

### Allgemeine Einstellungen

Diese Einstellungen gelten für alle Profile.

<p align="center"><img src="images/fm/de/general.png" alt="Allgemeine Einstellungen" width="80%"><br><em>Abbildung 24: Allgemeine Einstellungen</em></p>

- **Keyboardlayout Auswahl:** muss mit dem Tastaturlayout Ihres Computers oder Tablets übereinstimmen.
- **Sensor-Verstärkung:** legt fest, wie stark der Stick auf Kraft reagiert. *Hoch*: geringe Kraft reicht aus. *Gering*: mehr Kraft ist nötig. Nach einer Änderung wird der Stick kalibriert, bitte berühren Sie ihn daher kurz nicht. Überprüfen Sie danach die Einstellungen des Sticks, z.B. mit dem Einrichtungs-Assistenten.
- **Funktion des Summers (Buzzer):** Ein Ton zeigt an, welches Profil aktiviert wurde: durch seine Höhe, oder durch Höhe und Anzahl der Töne. *Nicht verwendet* schaltet alle Töne aus.
- **Zusätzliche Töne:** *Töne bei Kombinationen* führen durch Eingaben wie "Taster 1, dann Taster 2": ein kurzer Ton für jeden Schritt, ein weiterer, wenn die Kombination vollständig ist, und zwei tiefe Töne, falls sie nicht rechtzeitig fortgesetzt wurde. *Töne zum Anzeigen der Zeiten für langes Drücken* zeigen, dass eine Eingabe lange genug gehalten wurde. Gibt es für dieselbe Eingabe mehrere Zeiten, ist der Ton bei jeder weiteren höher.

### Bluetooth-Geräte

Diese Liste zeigt alle Computer, Handys und Tablets, die mit der FLipMouse gekoppelt sind. Wie Sie ein neues Gerät koppeln, ist im Kapitel [Bluetooth verwenden](#bluetooth-verwenden) beschrieben.

<p align="center"><img src="images/fm/de/bluetooth.png" alt="Gekoppelte Geräte" width="80%"><br><em>Abbildung 25: Gekoppelte Geräte</em></p>

Wählen Sie für jedes Gerät eine Option:

| Option | Bedeutung |
|---|---|
| Normal | das Gerät kann sich verbinden |
| Bevorzugt | solange dieses Gerät verbunden ist, erhält nur dieses Maus- und Tastaturaktionen. Alle anderen sind "inaktiv" |
| Gesperrt | das Gerät kann sich nicht mehr verbinden, bis Sie eine andere Option auswählen |

Bis zu **3 Geräte können gleichzeitig verbunden sein**, 15 können gekoppelt werden. Ohne bevorzugtes Gerät werden Maus- und Tastaturaktionen an alle verbundenen Geräte gesendet.

Der Mistkübel **entfernt eine Kopplung**. Bitte entfernen Sie sie auch in den Bluetooth-Einstellungen des Computers, Handys oder Tablets, sonst kann das Gerät nicht wieder gekoppelt werden. Wenn Sie Taster 1 etwa 4 Sekunden lang drücken, werden **alle** Kopplungen entfernt, ein langer Ton bestätigt das.

### Joystick über Bluetooth

Maus und Tastatur sind über Bluetooth immer verfügbar. Der Joystick ist ausgeschaltet, weil iPhones und iPads damit Probleme haben können. Wenn Sie den Joystick über Bluetooth verwenden möchten, z.B. für Spiele, klicken Sie auf **Joystick einschalten**. Entfernen Sie danach die Kopplungen auf beiden Seiten und koppeln Sie die Geräte erneut. Der Joystick über USB ist immer verfügbar.

### WLAN-Zugang

<p align="center"><img src="images/fm/de/wifi.png" alt="Der WLAN-Zugang ist eingeschaltet" width="80%"><br><em>Abbildung 26: Der WLAN-Zugang ist eingeschaltet</em></p>

Die Schaltfläche schaltet das WLAN von der FLipMouse ein und aus. Darunter werden der Name des Netzwerks und die Adresse angezeigt. Die Verwendung ist im Abschnitt [Öffnen über WLAN](#öffnen-über-wlan) beschrieben.

### Gerätefunktionen und Aktualisierungen

<p align="center"><img src="images/fm/de/updates.png" alt="Funktionen, Aktualisierungen und Tastenkombinationen" width="62%"><br><em>Abbildung 27: Funktionen, Aktualisierungen und Tastenkombinationen</em></p>

- **Funktionen und Sensoren** zeigt, was erkannt wurde.
- **Installierte Geräte-Firmware Version:** Die Schaltfläche öffnet eine Anleitung zum Installieren der aktuellen Firmware. Dafür ist ein Computer mit USB-Verbindung notwendig: Die Datei wird heruntergeladen, die FLipMouse erscheint als USB-Laufwerk, und Sie kopieren die Datei auf dieses Laufwerk. Danach startet das Gerät automatisch neu. Bitte erstellen Sie davor eine [Sicherung](#sicherungen-und-demo-profile) Ihrer Profile.
- **Installierte Bluetooth-Firmware Version:** Das Bluetooth-Modul hat eine eigene Firmware. Klicken Sie auf **Aktualisieren** und danach auf **Herunterladen und installieren**. Das dauert etwa 2 Minuten. Bitte lassen Sie die Seite geöffnet und im Vordergrund, und trennen Sie die FLipMouse nicht. Gekoppelte Geräte bleiben erhalten. Falls eine Aktualisierung fehlschlägt, kann sie jederzeit wiederholt werden.
- **Gerät zurücksetzen** löscht **alle Profile** und stellt die Standardeinstellungen wieder her.
- **Version dieser Webseite:** Bitte geben Sie diese an, wenn Sie ein Problem melden.

<p align="center"><img src="images/fm/de/module_update.png" alt="Aktualisierung des Bluetooth-Moduls" width="48%"><br><em>Abbildung 28: Aktualisierung des Bluetooth-Moduls</em></p>

**Tastenkombinationen** des Konfigurationsmanagers:

| Tasten | Funktion |
|---|---|
| Strg + 1 bis 7 | öffnet den Tab mit dieser Nummer |
| Strg + Leertaste | öffnet wieder den vorherigen Tab |
| F1 | öffnet das Benutzerhandbuch |
| Strg + C | kalibriert die Mittelposition des Sticks |
| Strg + B | zeigt / versteckt die analogen Werte in der Visualisierung |

## Tab Visualisierung

Dieser Tab zeigt live, was das Gerät erkennt. Verwenden Sie ihn, um Taster und Sensoren zu überprüfen.

<p align="center"><img src="images/fm/de/visualization.png" alt="Visualisierung: aktive Eingaben sind orange" width="85%"><br><em>Abbildung 29: Visualisierung: aktive Eingaben sind orange</em></p>

- **Eingaben:** Aktive sind hervorgehoben, darunter sehen Sie die aktuellen Werte der Sensoren.
- **Zuletzt ausgeführte Aktionen:** welche Eingabe welche Aktion ausgelöst hat.
- **Aktuell gedrückte Tasten von Maus und Tastatur:** zeigt, ob eine Taste noch gehalten wird.

Die horizontalen und vertikalen Werte des Sticks sollten nahe bei 0 liegen, wenn ihn niemand berührt. Falls nicht, kalibrieren Sie ihn. Wenn das nicht hilft, könnte es ein Problem mit dem Sensor geben. Der Druck sollte ohne Saugen oder Pusten etwa 512 betragen.

<!-- same page -->
## Bluetooth verwenden

### Neues Gerät koppeln

1. Stellen Sie die Verbindung des gewünschten Profils auf **BT**, siehe [Tab Profile](#tab-profile), und aktivieren Sie dieses Profil. Das Licht pulsiert, solange nichts verbunden ist.
2. Öffnen Sie die Bluetooth-Einstellungen am Computer, Handy oder Tablet und suchen Sie nach neuen Geräten.
3. Wählen Sie **FM3** und bestätigen Sie die Kopplung.

Das ist möglich, solange weniger als 3 Geräte verbunden sind. Verwenden Sie andernfalls **Neues Gerät koppeln** im Tab [Allgemein](#bluetooth-geräte): Ein Gerät wird getrennt und eine Verbindung bis zu 2 Minuten lang für ein neues Gerät freigehalten.

### Zwischen Geräten wechseln

Legen Sie ein Profil mit der Verbindung **USB** und eines mit **BT** an, und weisen Sie einem Taster die Aktion *Nächstes Profil laden* zu. So wechseln Sie zwischen einem Computer (USB-Kabel) und einem Tablet (Bluetooth).

Wenn mehrere Geräte über Bluetooth gekoppelt sind, verwenden Sie die Aktionen *Nächstes Bluetooth-Gerät aktivieren* oder *Bluetooth-Gerät per Name aktivieren*. Die Geräte müssen bereits verbunden sein. Maus- und Tastaturaktionen werden dann nur an das aktivierte Gerät gesendet.

### Handys und Tablets

- **Android:** Sobald die FLipMouse benutzt wird, erscheint ein Mauszeiger. Zur Steuerung von Apps mit wenigen Tastern gibt es in den Einstellungen zur Bedienungshilfe den *Schalterzugriff*.
- **iPhone und iPad:** Schalten Sie in den Einstellungen unter *Bedienungshilfen* – *Tippen* die Funktion *AssistiveTouch* ein, um einen Mauszeiger zu sehen. Zur Steuerung von Apps mit wenigen Tastern verwenden Sie die *Schaltersteuerung*, mit Tastatur-Aktionen wie Leertaste oder Eingabetaste.

## Fehlerbehebung

| Problem | Lösung |
|---|---|
| Die Liste der Geräte ist beim Verbinden leer | Verwenden Sie ein USB-Kabel mit Datenleitungen, kein reines Ladekabel. Stecken Sie das Gerät aus und wieder an und warten Sie einige Sekunden. Verwenden Sie Chrome oder Edge |
| "Verbindung zum Gerät nicht möglich" | Schließen Sie andere Fenster und Programme, die das Gerät verwenden, z.B. einen zweiten Tab mit dem Konfigurationsmanager |
| Aktionen haben keine Wirkung | Überprüfen Sie im Tab [Visualisierung](#tab-visualisierung), ob die Eingabe erkannt wird. Überprüfen Sie, ob die Verbindung des Profils (USB oder BT) stimmt |
| Falsche Zeichen werden geschrieben | Wählen Sie das richtige Tastaturlayout im Tab [Allgemein](#tab-allgemein) |
| Aktionen werden verzögert ausgeführt | Für diese Eingabe gibt es auch eine Kombination, mehrfaches oder langes Drücken, siehe [Welche Aktion wird ausgeführt?](#welche-aktion-wird-ausgeführt) |
| Eine Taste oder Maustaste bleibt gedrückt | Es wurde eine Aktion zum Umschalten verwendet: führen Sie sie nochmals aus |
| Der Mauszeiger bewegt sich von selbst | Berühren Sie den Stick nicht und klicken Sie auf **Kalibrieren**. Wenn das öfter vorkommt, erhöhen Sie die Deadzone |
| Saugen oder Pusten wird nicht oder zu oft erkannt | Verwenden Sie den [Einrichtungs-Assistenten](#einrichtungs-assistent). Überprüfen Sie, ob das Mundstück fest sitzt und ob der Filter nass oder verschmutzt ist |
| Ein Bluetooth-Gerät kann sich nicht verbinden | Entfernen Sie die Kopplung auf **beiden** Seiten, warten Sie einige Sekunden und koppeln Sie erneut. Überprüfen Sie, ob das Gerät gesperrt oder ein anderes bevorzugt ist |
| iPhone oder iPad hat Probleme mit der Verbindung | Schalten Sie den [Joystick über Bluetooth](#joystick-über-bluetooth) aus und koppeln Sie erneut |
| Der Joystick funktioniert nicht über Bluetooth | Schalten Sie den [Joystick über Bluetooth](#joystick-über-bluetooth) ein und koppeln Sie erneut |
| Die Seite öffnet sich über WLAN nicht | Schalten Sie die mobilen Daten aus, öffnen Sie `http://10.1.1.1` in einem Browser, und überprüfen Sie, ob bereits ein anderes Gerät verbunden ist |
| Nichts funktioniert mehr | Verwenden Sie **Gerät zurücksetzen** im Tab [Allgemein](#gerätefunktionen-und-aktualisierungen). Alle Profile werden gelöscht, laden Sie danach eine Sicherung hoch |

Wenn das nicht hilft, melden Sie das Problem bitte auf [GitHub](https://github.com/asterics/FLipMouse/issues) oder schreiben Sie uns eine [E-Mail](#kontakt).

## Reinigung und Wartung

Wenn das Mundstück mit den Lippen verwendet wird, ist eine sorgfältige Reinigung unerlässlich, um Bakterien und gesundheitliche Probleme zu vermeiden! Bitte lesen Sie dieses Kapitel sorgfältig.

### Hygiene und Risiken

1. Ein Mundstück darf nur von **einer Person** benutzt werden.
2. Der Filter muss ausgetauscht werden, sobald Speichel oder Schmutz darin zu sehen ist.
3. Das Mundstück muss alle 7 Tage gereinigt werden, und sobald Speichel oder Schmutz darin zu sehen ist.

> **Achtung:** Bei mangelnder Hygiene, insbesondere wenn das Mundstück von mehreren Personen benutzt wird, können Hautausschläge entstehen, Viren und Bakterien übertragen werden und Krankheiten verursachen, und sich gesundheitsgefährdender Schmutz im Mundstück ablagern.

Eine falsche Position der FLipMouse kann nach längerer Zeit unangenehm werden und zu Muskelkrämpfen oder Muskelschmerzen führen. Achten Sie auf eine bequeme Position und planen Sie Pausen ein.

### Austausch des Speichelfilters

Der Filter befindet sich im Inneren des Acrylglasrohrs. Normalerweise gelangt kaum Speichel in den Stick, das hängt jedoch stark von der Person ab. Der Filter hält Feuchtigkeit vom Drucksensor fern. Falls erforderlich, kann zusätzlich oder stattdessen ein hydrophober Membranfilter verwendet werden: Er wird zwischen dem Acrylglasrohr und dem Luer-Lock-Adapter eingesetzt.

<p align="center"><img src="images/photos/filter_1_remove.jpg" alt="Eine normale Schraube in den Filter drehen" width="60%"><br><em>Abbildung 30: Eine normale Schraube in den Filter drehen</em></p>

<p align="center"><img src="images/photos/filter_2_removed.jpg" alt="Den Filter herausziehen" width="60%"><br><em>Abbildung 31: Den Filter herausziehen</em></p>

<p align="center"><img src="images/photos/filter_3_insert.jpg" alt="Einen neuen Filter in das Rohr schieben" width="60%"><br><em>Abbildung 32: Einen neuen Filter in das Rohr schieben</em></p>

### Desinfektion des Mundstücks

Entfernen Sie den Filter und legen Sie das Mundstück für **mindestens 5 Minuten in kochendes Wasser**. Lassen Sie es trocknen, bevor Sie es wieder verwenden.

### Ersatzteile

Mundstücke und Filter sind bei der AsTeRICS Foundation erhältlich. Weitere Informationen finden Sie auf der [FLipMouse-Seite](https://www.asterics-foundation.org/projekte-2/flipmouse/), oder schreiben Sie eine [E-Mail](#kontakt).

### Modifizieren des Mundstücks

Manche Benutzerinnen und Benutzer bevorzugen eine andere Form des Mundstücks. Einweg-Zigarettenspitzen sind eine günstige Lösung: Verbinden Sie sie mit einem kleinen Messingrohr, oder schneiden Sie sie so zu, dass sie fest im Acrylglasrohr sitzen.

<p align="center"><img src="images/photos/mouthpiece_modified.jpg" alt="Modifizierte Mundstücke mit Zigarettenspitzen" width="42%"> <img src="images/photos/mouthpiece_tips.jpg" alt="Modifizierte Mundstücke mit Zigarettenspitzen" width="42%"><br><em>Abbildung 33: Modifizierte Mundstücke mit Zigarettenspitzen</em></p>

Unabhängig von der Modifikation: Achten Sie stets auf Hygiene und reinigen Sie auch diese Mundstücke wie oben beschrieben.

## Anhang

### Makrobefehle

`<n>` ist eine Zahl, `<Text>` ein Text. Befehle werden durch Strichpunkte getrennt, z.B. `CL;WA 500;KW Hallo!`

| Befehl | Funktion | Beispiel |
|---|---|---|
| `CL` `CR` `CM` | Klick linke / rechte / mittlere Maustaste | |
| `CD` | Doppelklick linke Maustaste | |
| `HL` `HR` `HM` | linke / rechte / mittlere Maustaste halten | |
| `RL` `RR` `RM` | linke / rechte / mittlere Maustaste loslassen | |
| `TL` `TR` `TM` | linke / rechte / mittlere Maustaste umschalten | |
| `WU` | nach unten scrollen | |
| `WD` | nach oben scrollen | |
| `MX <n>` | Maus horizontal bewegen | `MX 4`: nach rechts, `MX -4`: nach links |
| `MY <n>` | Maus vertikal bewegen | `MY 10`: nach unten, `MY -10`: nach oben |
| `KW <Text>` | Text schreiben | `KW Hallo!` |
| `KP <Tasten>` | Tasten drücken und wieder loslassen | `KP KEY_CTRL KEY_C` |
| `KH <Tasten>` | Tasten halten | `KH KEY_LEFT` |
| `KT <Tasten>` | Tasten umschalten: drücken oder loslassen | `KT KEY_SHIFT` |
| `KR <Tasten>` | bestimmte Tasten loslassen | `KR KEY_LEFT` |
| `RA` | alle Tasten und Maustasten loslassen | |
| `WA <n>` | warten, in Millisekunden | `WA 500`: eine halbe Sekunde |
| `J0 <n>` `J1 <n>` | Joystick 1: x-Achse, y-Achse | `J0 0`: links, `J0 512`: Mitte, `J0 1023`: rechts |
| `J2 <n>` `J3 <n>` | Joystick 2: x-Achse, y-Achse | |
| `J4 <n>` `J5 <n>` | Joystick 3: x-Achse, y-Achse | |
| `JP <n>` | Joystick-Button drücken | `JP 1` |
| `JR <n>` | Joystick-Button loslassen | `JR 1` |
| `JH <n>` | Hat-Position setzen: 0, 45, 90 … 315, oder -1 für die Mitte | `JH 90`: rechts |
| `NE` | nächstes Profil laden | |
| `LO <Text>` | Profil per Name laden | `LO Maus` |
| `BN` | nächstes Bluetooth-Gerät aktivieren | |
| `BA <Text>` | Bluetooth-Gerät per Name aktivieren | `BA Tablet` |
| `WF` | WLAN-Zugang ein- oder ausschalten | |
| `CA` | Mittelposition des Sticks kalibrieren | |
| `IP <Text>` | Infrarot-Kommando abspielen | `IP lauter` |
| `IH <Text>` `IS` | Infrarot-Kommando halten / stoppen | |

Vor Strichpunkten und umgekehrten Schrägstrichen innerhalb eines Textes ist ein umgekehrter Schrägstrich notwendig: `KW a\;b`. Alle Befehle für Entwicklerinnen und Entwickler sind im [Quellcode](../../src/commands.h) und in der [Protokollbeschreibung](../protocol.md) dokumentiert (englisch).

### Tastennamen

| Gruppe | Namen |
|---|---|
| Buchstaben | `KEY_A` bis `KEY_Z` |
| Ziffern | `KEY_0` bis `KEY_9` |
| Funktionstasten | `KEY_F1` bis `KEY_F24` |
| Umschalttasten | `KEY_SHIFT` `KEY_CTRL` (Strg) `KEY_ALT` `KEY_RIGHT_ALT` (Alt Gr) `KEY_GUI` (Windows- / Befehlstaste) `KEY_RIGHT_GUI` |
| Navigation | `KEY_UP` `KEY_DOWN` `KEY_LEFT` `KEY_RIGHT` `KEY_PAGE_UP` `KEY_PAGE_DOWN` `KEY_HOME` `KEY_END` |
| Bearbeiten | `KEY_ENTER` `KEY_SPACE` `KEY_TAB` `KEY_BACKSPACE` `KEY_DELETE` `KEY_INSERT` `KEY_ESC` |
| Weitere Tasten | `KEY_CAPS_LOCK` `KEY_NUM_LOCK` `KEY_SCROLL_LOCK` `KEY_PAUSE` `KEY_PRINTSCREEN` `KEY_MENU` |
| Satzzeichen | `KEY_COMMA` `KEY_PERIOD` `KEY_SEMICOLON` `KEY_MINUS` `KEY_EQUAL` `KEY_SLASH` `KEY_BACKSLASH` `KEY_LEFT_BRACE` `KEY_RIGHT_BRACE` `KEY_QUOTE` `KEY_TILDE` |
| Ziffernblock | `KEYPAD_0` bis `KEYPAD_9` `KEYPAD_PLUS` `KEYPAD_MINUS` `KEYPAD_ASTERIX` `KEYPAD_SLASH` `KEYPAD_ENTER` `KEYPAD_PERIOD` |

## Kontakt

**AsTeRICS Foundation**<br>
Webseite: [www.asterics-foundation.org](https://www.asterics-foundation.org)<br>
E-Mail: <office@asterics-foundation.org>

### Haftungsausschluss

Die AsTeRICS Foundation übernimmt keine Gewährleistung und Haftung für die Funktionsfähigkeit der beschriebenen Geräte und Software sowie für die Richtigkeit der Dokumentation. Weiters haftet die AsTeRICS Foundation nicht für gesundheitliche Schäden, die durch die Verwendung der beschriebenen Hard- und Software entstehen. Die Nutzung der bereitgestellten Module und Informationen erfolgt auf eigene Gefahr!

### Danksagung

Dieses Projekt wurde teilweise von der Stadt Wien, Magistratsabteilung für Wirtschaft, Arbeit und Statistik (MA 23), im Rahmen der F&E-Projekte AsTeRICS Academy (14-02), ToRaDes (18-04), Wissensdrehscheibe für Barrierefreie Technologien (WBT, 26-02) und InDiKo (38-09) an der FH Technikum Wien finanziert.

<p align="center"><img src="images/logo_funding.svg" alt="Logos: Stadt Wien MA 23 und Projekte" width="70%"></p>
