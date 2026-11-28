/**
 * VehicleBenchmark.js
 * Numerical Linearization, Eigenvalue Extraction, and Steady-State Cornering Validation
 * for Academic Publication Verification of Motorcycle11DOF
 */
export class VehicleBenchmark {
  constructor(bikeModel, riderModel) {
    this.bike = bikeModel;
    this.rider = riderModel;
  }

  /**
   * Find vertical & pitch static trim equilibrium at forward speed U0
   */
  trimStraightRunning(U0) {
    this.bike.reset(U0);
    // Settle vertical heave, pitch, and suspension sag with roll/steer locked
    for (let i = 0; i < 600; i++) {
      this.bike.step(0.002, { tauSteer: 0, throttle: 0.12, brakeF: 0, brakeR: 0 });
      this.bike.state[0] = 0;
      this.bike.state[1] = 0;
      this.bike.state[3] = 0;  // phi = 0
      this.bike.state[5] = 0;  // psi = 0
      this.bike.state[6] = 0;  // delta = 0
      this.bike.state[9] = U0; // vx = U0
      this.bike.state[10] = 0; // vy = 0
      this.bike.state[12] = 0; // p = 0
      this.bike.state[14] = 0; // r = 0
      this.bike.state[15] = 0; // d_delta = 0
    }
    return new Float64Array(this.bike.state);
  }

  /**
   * Compute numerical Jacobian of the lateral/roll/steer/yaw subsystem at speed U0
   * Perturbed states: [vy(10), phi(3), delta(6), p(12), r(14), d_delta(15)]
   */
  linearizeLateralDynamics(U0, eps = 1e-5) {
    const sEq = this.trimStraightRunning(U0);
    const uEq = { tauSteer: 0, tauLean: 0, throttle: 0.12, brakeF: 0, brakeR: 0 };
    const idxList = [10, 3, 6, 12, 14, 15];
    const n = idxList.length;
    const A = Array.from({ length: n }, () => new Float64Array(n));

    for (let col = 0; col < n; col++) {
      const sIdx = idxList[col];
      const sPlus = new Float64Array(sEq);
      const sMinus = new Float64Array(sEq);
      sPlus[sIdx] += eps;
      sMinus[sIdx] -= eps;

      const fPlus = this.bike.derivatives(sPlus, uEq);
      const fMinus = this.bike.derivatives(sMinus, uEq);

      for (let row = 0; row < n; row++) {
        const rIdx = idxList[row];
        A[row][col] = (fPlus[rIdx] - fMinus[rIdx]) / (2 * eps);
      }
    }
    return A;
  }

  /**
   * QR-algorithm eigenvalue solver for small real matrices (returns [{re, im}, ...])
   */
  computeEigenvalues(Ain, maxIter = 200) {
    const n = Ain.length;
    const H = Ain.map(row => Array.from(row));

    // Hessenberg reduction
    for (let k = 0; k < n - 2; k++) {
      let norm = 0;
      for (let i = k + 1; i < n; i++) norm += H[i][k] * H[i][k];
      norm = Math.sqrt(norm);
      if (norm < 1e-12) continue;
      const alpha = H[k + 1][k] >= 0 ? -norm : norm;
      const r = Math.sqrt(0.5 * (alpha * alpha - H[k + 1][k] * alpha));
      const v = new Float64Array(n);
      v[k + 1] = (H[k + 1][k] - alpha) / (2 * r);
      for (let i = k + 2; i < n; i++) v[i] = H[i][k] / (2 * r);

      for (let j = k; j < n; j++) {
        let dot = 0;
        for (let i = k + 1; i < n; i++) dot += v[i] * H[i][j];
        for (let i = k + 1; i < n; i++) H[i][j] -= 2 * v[i] * dot;
      }
      for (let i = 0; i < n; i++) {
        let dot = 0;
        for (let j = k + 1; j < n; j++) dot += H[i][j] * v[j];
        for (let j = k + 1; j < n; j++) H[i][j] -= 2 * dot * v[j];
      }
    }

    // Unshifted QR iterations
    for (let iter = 0; iter < maxIter; iter++) {
      const Q = Array.from({ length: n }, (_, i) => {
        const row = new Float64Array(n);
        row[i] = 1.0;
        return row;
      });
      for (let i = 0; i < n - 1; i++) {
        const a = H[i][i], b = H[i + 1][i];
        const hyp = Math.hypot(a, b);
        if (hyp < 1e-12) continue;
        const c = a / hyp, s = b / hyp;
        for (let j = i; j < n; j++) {
          const t1 = c * H[i][j] + s * H[i + 1][j];
          const t2 = -s * H[i][j] + c * H[i + 1][j];
          H[i][j] = t1;
          H[i + 1][j] = t2;
        }
        for (let k = 0; k < n; k++) {
          const q1 = c * Q[k][i] + s * Q[k][i + 1];
          const q2 = -s * Q[k][i] + c * Q[k][i + 1];
          Q[k][i] = q1;
          Q[k][i + 1] = q2;
        }
      }
      // H = R * Q
      const nextH = Array.from({ length: n }, () => new Float64Array(n));
      for (let i = 0; i < n; i++) {
        for (let j = 0; j < n; j++) {
          let sum = 0;
          for (let k = i; k < n; k++) sum += H[i][k] * Q[k][j];
          nextH[i][j] = sum;
        }
      }
      for (let i = 0; i < n; i++) H[i] = Array.from(nextH[i]);
    }

    // Extract real & 2x2 complex conjugate blocks
    const eigs = [];
    let i = 0;
    while (i < n) {
      if (i < n - 1 && Math.abs(H[i + 1][i]) > 1e-4) {
        const tr = H[i][i] + H[i + 1][i + 1];
        const det = H[i][i] * H[i + 1][i + 1] - H[i][i + 1] * H[i + 1][i];
        const disc = tr * tr - 4 * det;
        if (disc < 0) {
          eigs.push({ re: 0.5 * tr, im: 0.5 * Math.sqrt(-disc) });
          eigs.push({ re: 0.5 * tr, im: -0.5 * Math.sqrt(-disc) });
        } else {
          eigs.push({ re: 0.5 * (tr + Math.sqrt(disc)), im: 0 });
          eigs.push({ re: 0.5 * (tr - Math.sqrt(disc)), im: 0 });
        }
        i += 2;
      } else {
        eigs.push({ re: H[i][i], im: 0 });
        i += 1;
      }
    }
    return eigs;
  }

  /**
   * Sweep speed v in [vMin, vMax] and export CSV of open-loop 11-DOF eigenvalues
   */
  exportEigenvalueSweepCSV(vMin = 2.0, vMax = 35.0, vStep = 1.0) {
    const rows = ['speed_mps,eig_idx,real_part,imag_part'];
    for (let v = vMin; v <= vMax + 1e-6; v += vStep) {
      const A = this.linearizeLateralDynamics(v);
      const eigs = this.computeEigenvalues(A);
      eigs.forEach((e, idx) => {
        rows.push(`${v.toFixed(1)},${idx},${e.re.toFixed(4)},${e.im.toFixed(4)}`);
      });
    }
    return rows.join('\n');
  }
}
