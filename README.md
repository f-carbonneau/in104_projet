# in104_projet
# Simulateur de guidage de fusée 2D (Projet IN104)

Ce projet consiste à programmer le pilotage automatique d'une fusée en 2D chargée de traverser un champ d'astéroïdes (fixes et mobiles) jusqu'à une cible, sans collision. Il a été réalisé en binôme dans le cadre du cours d'informatique **IN104** à l'**ENSTA Paris**.

## Ce que fait le programme

Le projet combine deux langages :
* **En C** : le « cerveau » de la fusée, compilé sous forme de bibliothèque partagée (`librocket.so`).
  * `src/trajectory_generator.c` : calcule un chemin de points de passage (*waypoints*) pour contourner les astéroïdes.
  * `src/controller.c` : ajuste en temps réel (60 fois par seconde) la poussée du moteur principal et des propulseurs latéraux pour suivre ce chemin.
* **En Python** : le simulateur physique et l'affichage graphique (`sim/`), réalisé avec la bibliothèque `pygame`.

## Structure des fichiers

* `include/rocket_api.h` : définitions des structures de données échangées entre le C et le Python.
* `src/` : code source en C (générateur de trajectoire et contrôleur).
* `sim/` : moteur physique et interface visuelle de la simulation.
* `Makefile` : automatise la compilation du code C.
* `requirements.txt` : liste des bibliothèques Python nécessaires.

## Comment lancer le projet

### 1. Installer les dépendances et compiler
Ouvre un terminal à la racine du dossier et exécute :

```bash
pip install -r requirements.txt
make src
```
### Projet réalisé en binome par Titouan Bouvet-Boully et Félix Carbonneau
