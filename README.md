# in104_projet
# Simulateur de trajectoire et guidage de fusée 2D (Projet IN104)

Algorithme de planification de trajectoire et de contrôle d'attitude pour le guidage autonome d'une fusée 2D dans un champ d'astéroïdes statiques et mobiles, réalisé en binôme à l'**ENSTA Paris**.

## Architecture du projet

* **`include/rocket_api.h`** : structures de données partagées entre le moteur C et le simulateur Python (`PlanningProblem`, `Trajectory`, `ControlInput`, `ControlOutput`).
* **`src/trajectory_generator.c`** : génération de trajectoire sans collision (`generate_trajectory`) et construction du graphe d'exploration.
* **`src/controller.c`** : loi de commande à 60 Hz (`controller_step`) pilotant la poussée principale et les propulseurs latéraux d'attitude.
* **`sim/`** : simulateur physique et rendu temps réel en Python (`pygame`, `ctypes`) intégrant la dynamique translationnelle/rotationnelle et l'amortissement linéaire.
* **`Makefile`** : compilation du code C en bibliothèque partagée (`src/librocket.so`).

## Installation et lancement

### Prérequis
* Compilateur C (`gcc` ou `cc`) et `make`
* Python 3 avec `pygame`

### Compilation et exécution
```bash
# 1. Créer un environnement virtuel et installer les dépendances
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

# 2. Compiler la bibliothèque C
make src

# 3. Visualiser la trajectoire planifiée (mode plan)
python3 -m sim.run --map moving_gate --mode plan --show-safety --show-prediction

# 4. Lancer la simulation complète de vol (mode flight)
python3 -m sim.run --map patrol_crossing --mode flight --show-safety --show-prediction
