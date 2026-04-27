# Explication: Le Profil d'Obstacle dans l'Intégration Numérique

Dans le contexte du simulateur de freinage autonome (**Système MAGI**), le "Profil d'Obstacle" représente la fonction mathématique $f(x)$ que nous essayons d'intégrer.

## Pourquoi est-ce important ?

L'intégration numérique (ou quadrature) consiste à estimer l'aire sous une courbe à partir de points discrets. Dans un système de navigation autonome (LiDAR/Radar) :
1. **La Réalité (Courbe Continue)** : L'obstacle a une forme physique réelle et continue.
2. **Le Capteur (Points Discrets)** : Le LiDAR ne voit pas la courbe entière, il ne reçoit que des impulsions à des intervalles réguliers ($h$).
3. **Le Calcul (Modèle Mathématique)** : L'ordinateur doit "reconstruire" la forme de l'obstacle pour calculer le volume ou la distance exacte afin d'ajuster le freinage.

## La Différence selon les Profils

Le choix d'une méthode d'intégration (Rectangle, Trapèze, Simpson) a un impact différent selon la "complexité" du profil :

| Type de Profil | Description Mathématique | Impact de la Méthode |
| :--- | :--- | :--- |
| **Linéaire (Mur)** | Une pente droite ($f(x) = ax + b$). | La méthode du **Trapèze** est exacte. Le Rectangle fait une erreur systématique. |
| **Parabolique (Voiture)** | Une courbe lisse ($f(x) = ax^2 + bx + c$). | La méthode de **Simpson** est exacte, car elle utilise des polynômes de degré 2. |
| **Complexe (Piéton/Objet)** | Courbes irrégulières avec beaucoup de variations. | Seule la méthode de **Simpson** (ou plus haut) permet de capturer les détails sans nécessiter des milliers de points de capteur. |

## Pourquoi l'avons-nous simplifié ?

Nous avons retiré la sélection manuelle pour nous concentrer sur un **profil dynamique simulé**. 
Actuellement, le système génère un profil qui combine une courbe gaussienne (la masse de l'obstacle) et un bruit de capteur. 

Cela permet de démontrer la supériorité de la méthode de **Simpson** : même sur un profil complexe et "bruité", elle converge vers la solution réelle bien plus rapidement que les méthodes primitives, garantissant ainsi un arrêt de sécurité optimal pour **CAR1**.

---
> [!IMPORTANT]
> **Erreur de Quadrature = Risque de Collision**
> Si le profil est mal intégré (erreur > 1.5%), le système MAGI considère que l'estimation de la distance est fausse, ce qui simule un freinage tardif ou insuffisant.
