import numpy as np

def dh_matrix(theta, alpha, d, a):
    """Gera a matriz de transformação homogênea DH"""
    theta = np.deg2rad(theta)  # converte para radianos
    alpha = np.deg2rad(alpha)

    return np.array([
        [np.cos(theta), -np.sin(theta) * np.cos(alpha), np.sin(theta) * np.sin(alpha), a * np.cos(theta)],
        [np.sin(theta), np.cos(theta) * np.cos(alpha), -np.cos(theta) * np.sin(alpha), a * np.sin(theta)],
        [0, np.sin(alpha), np.cos(alpha), d],
        [0, 0, 0, 1]
    ])

def forward_kinematics(theta1, theta2, L1, L2):
    # Parâmetros DH do manipulador
    T01 = dh_matrix(theta1, 90, L1, 0)
    T12 = dh_matrix(theta2, 0, 0, L2)
    
    # Transformação total
    T02 = np.dot(T01, T12)
    
    # Posição do efetuador final
    pos = T02[0:3, 3]
    # Orientação (matriz de rotação)
    R = T02[0:3, 0:3]
    
    return pos, R, T02

# Exemplo de uso
theta1 = 45   # graus
theta2 = 30   # graus
L1 = 10
L2 = 5

pos, R, T02 = forward_kinematics(theta1, theta2, L1, L2)

print("Posição do efetuador final (x, y, z):", pos)
print("\nMatriz de rotação (orientação):\n", R)
print("\nMatriz homogênea T02:\n", T02)
