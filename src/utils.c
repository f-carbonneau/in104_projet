#include <stdio.h>
#include <stdlib.h>

// Produit de deux matrices carrées de taille n
// Résultat stocké dans C = A * B
void produit_matrices(int n, double A[n][n], double B[n][n], double C[n][n]) {
    for (int i = 0; i < n; i++) {
        for (int j = 0; j < n; j++) {
            C[i][j] = 0.0;
            for (int k = 0; k < n; k++) {
                C[i][j] += A[i][k] * B[k][j];
            }
        }
    }
}

// Version avec allocation dynamique (pointeurs)
double** produit_matrices_dyn(int n, double** A, double** B) {
    double** C = malloc(n * sizeof(double*));
    for (int i = 0; i < n; i++) {
        C[i] = calloc(n, sizeof(double));
        for (int j = 0; j < n; j++) {
            for (int k = 0; k < n; k++) {
                C[i][j] += A[i][k] * B[k][j];
            }
        }
    }
    return C;
}

void afficher_matrice(int n, double** M) {
    for (int i = 0; i < n; i++) {
        for (int j = 0; j < n; j++)
            printf("%8.2f ", M[i][j]);
        printf("\n");
    }
}

int main() {
    int n = 3;

    // Allocation dynamique
    double** A = malloc(n * sizeof(double*));
    double** B = malloc(n * sizeof(double*));
    for (int i = 0; i < n; i++) {
        A[i] = malloc(n * sizeof(double));
        B[i] = malloc(n * sizeof(double));
        for (int j = 0; j < n; j++) {
            A[i][j] = i * n + j + 1;  // 1, 2, 3, ...
            B[i][j] = (i == j) ? 1.0 : 0.0;  // Matrice identité
        }
    }

    double** C = produit_matrices_dyn(n, A, B);

    printf("Matrice A:\n");
    afficher_matrice(n, A);
    printf("\nMatrice B (identite):\n");
    afficher_matrice(n, B);
    printf("\nResultat A * B:\n");
    afficher_matrice(n, C);

    // Libération mémoire
    for (int i = 0; i < n; i++) {
        free(A[i]); free(B[i]); free(C[i]);
    }
    free(A); free(B); free(C);

    return 0;
}