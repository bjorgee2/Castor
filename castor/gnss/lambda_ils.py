"""LAMBDA integer least-squares ambiguity estimation (Teunissen 1995).

Port of the decorrelation and search procedure used by RTKLIB (lambda.c,
de Jonge & Tiberius 1996).
"""
from __future__ import annotations

import math

import numpy as np


def _ld(Q: np.ndarray):
    n = Q.shape[0]
    A = Q.copy()
    L = np.zeros((n, n))
    D = np.zeros(n)
    for i in range(n - 1, -1, -1):
        D[i] = A[i, i]
        if D[i] <= 0.0:
            raise np.linalg.LinAlgError("LD factorisation failed")
        a = math.sqrt(D[i])
        for j in range(i + 1):
            L[i, j] = A[i, j] / a
        for j in range(i):
            for k in range(j + 1):
                A[j, k] -= L[i, k] * L[i, j]
        for j in range(i + 1):
            L[i, j] /= L[i, i]
    return L, D


def _gauss(L, Z, i, j):
    mu = round(L[i, j])
    if mu:
        L[i:, j] -= mu * L[i:, i]
        Z[:, j] -= mu * Z[:, i]


def _perm(L, D, j, delta, Z):
    n = len(D)
    eta = D[j] / delta
    lam = D[j + 1] * L[j + 1, j] / delta
    D[j] = eta * D[j + 1]
    D[j + 1] = delta
    for k in range(j):
        a0, a1 = L[j, k], L[j + 1, k]
        L[j, k] = -L[j + 1, j] * a0 + a1
        L[j + 1, k] = eta * a0 + lam * a1
    L[j + 1, j] = lam
    for k in range(j + 2, n):
        L[k, j], L[k, j + 1] = L[k, j + 1], L[k, j]
    Z[:, [j, j + 1]] = Z[:, [j + 1, j]]


def _reduction(L, D, Z):
    n = len(D)
    j = k = n - 2
    while j >= 0:
        if j <= k:
            for i in range(j + 1, n):
                _gauss(L, Z, i, j)
        delta = D[j] + L[j + 1, j] ** 2 * D[j + 1]
        if delta + 1e-6 < D[j + 1]:
            _perm(L, D, j, delta, Z)
            k = j
            j = n - 2
        else:
            j -= 1


def _sgn(x):
    return -1.0 if x <= 0 else 1.0


def _search(L, D, zs, m=2, loopmax=10000):
    n = len(D)
    S = np.zeros((n, n))
    dist = np.zeros(n)
    zb = np.zeros(n)
    z = np.zeros(n)
    step = np.zeros(n)
    k = n - 1
    zb[k] = zs[k]
    z[k] = round(zb[k])
    y = zb[k] - z[k]
    step[k] = _sgn(y)
    sols, dists = [], []
    maxdist = 1e99
    for _ in range(loopmax):
        newdist = dist[k] + y * y / D[k]
        if newdist < maxdist:
            if k != 0:
                k -= 1
                dist[k] = newdist
                for i in range(k + 1):
                    S[k, i] = S[k + 1, i] + (z[k + 1] - zb[k + 1]) * L[k + 1, i]
                zb[k] = zs[k] + S[k, k]
                z[k] = round(zb[k])
                y = zb[k] - z[k]
                step[k] = _sgn(y)
            else:
                if len(sols) < m:
                    sols.append(z.copy())
                    dists.append(newdist)
                else:
                    imax = int(np.argmax(dists))
                    if newdist < dists[imax]:
                        sols[imax] = z.copy()
                        dists[imax] = newdist
                    maxdist = max(dists)
                if len(sols) == m:
                    maxdist = max(dists)
                z[0] += step[0]
                y = zb[0] - z[0]
                step[0] = -step[0] - _sgn(step[0])
        else:
            if k == n - 1:
                break
            k += 1
            z[k] += step[k]
            y = zb[k] - z[k]
            step[k] = -step[k] - _sgn(step[k])
    order = np.argsort(dists)
    return [sols[i] for i in order], [dists[i] for i in order]


def lambda_ils(a: np.ndarray, Q: np.ndarray, m: int = 2):
    """Return the m best integer vectors, their squared distances and the
    bootstrapped success rate (a lower bound of the ILS success rate)."""
    L, D = _ld(Q)
    n = len(a)
    Z = np.eye(n)
    _reduction(L, D, Z)
    z = Z.T @ a
    sols, dists = _search(L, D, z, m)
    Zinv_T = np.linalg.inv(Z.T)
    ps = 1.0
    for d in D:
        ps *= math.erf(1.0 / (2.0 * math.sqrt(2.0 * d)))  # 2*Phi(1/(2 sigma)) - 1
    return [np.rint(Zinv_T @ s) for s in sols], dists, ps
