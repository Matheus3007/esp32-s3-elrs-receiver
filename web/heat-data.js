// Made by tests/heat_sim.c. Simulated, not measured. parts, mA: waiting, frequency generator, cores, receiver, replies. lo, mid, hi: degrees above the room. clock 3: 40 MHz and the radio off between packets, where the board has measured that this is cooler.
const HEAT = {
  modes: [
    { every: 1, clock: 240, rec: 248.0, avg: 4.0, max: 8, mA: 101.2, lo: 49.5, mid: 60.4, hi: 72.2, parts: [46.27, 19.27, 15.97, 17.76, 1.92] },
    { every: 2, clock: 240, rec: 126.6, avg: 6.1, max: 12, mA: 89.7, lo: 44.4, mid: 53.6, hi: 63.5, parts: [46.27, 23.77, 8.64, 9.06, 1.92] },
    { every: 4, clock: 240, rec: 64.8, avg: 10.2, max: 20, mA: 83.8, lo: 41.4, mid: 50.2, hi: 59.6, parts: [46.27, 26.06, 4.92, 4.64, 1.92] },
    { every: 8, clock: 240, rec: 35.9, avg: 18.0, max: 36, mA: 81.1, lo: 39.8, mid: 48.4, hi: 57.8, parts: [46.27, 27.13, 3.18, 2.57, 1.92] },
    { every: 16, clock: 240, rec: 21.5, avg: 33.0, max: 68, mA: 79.7, lo: 39.0, mid: 47.6, hi: 56.9, parts: [46.27, 27.67, 2.30, 1.54, 1.92] },
    { every: 1, clock: 80, rec: 248.0, avg: 4.0, max: 8, mA: 99.4, lo: 47.7, mid: 59.3, hi: 72.0, parts: [44.52, 19.27, 15.97, 17.76, 1.92] },
    { every: 2, clock: 80, rec: 126.6, avg: 6.1, max: 12, mA: 84.2, lo: 41.1, mid: 50.4, hi: 60.2, parts: [40.79, 23.77, 8.64, 9.06, 1.92] },
    { every: 4, clock: 80, rec: 64.8, avg: 10.2, max: 20, mA: 76.3, lo: 37.3, mid: 45.7, hi: 54.5, parts: [38.77, 26.06, 4.92, 4.64, 1.92] },
    { every: 8, clock: 80, rec: 35.9, avg: 18.0, max: 36, mA: 72.6, lo: 35.3, mid: 43.4, hi: 52.2, parts: [37.83, 27.13, 3.18, 2.57, 1.92] },
    { every: 16, clock: 80, rec: 21.5, avg: 33.0, max: 68, mA: 70.8, lo: 34.3, mid: 42.3, hi: 51.0, parts: [37.36, 27.67, 2.30, 1.54, 1.92] },
    { every: 1, clock: 40, rec: 248.0, avg: 4.0, max: 8, mA: 96.9, lo: 45.0, mid: 57.9, hi: 71.8, parts: [41.97, 19.27, 15.97, 17.76, 1.92] },
    { every: 2, clock: 40, rec: 126.6, avg: 6.1, max: 12, mA: 76.2, lo: 36.5, mid: 45.6, hi: 55.5, parts: [32.81, 23.77, 8.64, 9.06, 1.92] },
    { every: 4, clock: 40, rec: 64.8, avg: 10.2, max: 20, mA: 65.4, lo: 31.5, mid: 39.1, hi: 47.2, parts: [27.86, 26.06, 4.92, 4.64, 1.92] },
    { every: 8, clock: 40, rec: 35.9, avg: 18.0, max: 36, mA: 60.3, lo: 28.9, mid: 36.1, hi: 43.7, parts: [25.54, 27.13, 3.18, 2.57, 1.92] },
    { every: 16, clock: 40, rec: 21.5, avg: 33.0, max: 68, mA: 57.8, lo: 27.6, mid: 34.6, hi: 42.0, parts: [24.38, 27.67, 2.30, 1.54, 1.92] },
    { every: 1, clock: 3, rec: 248.0, avg: 4.0, max: 8, mA: 96.9, lo: 45.0, mid: 57.9, hi: 71.8, parts: [41.97, 19.27, 15.97, 17.76, 1.92] },
    { every: 2, clock: 3, rec: 126.6, avg: 6.1, max: 12, mA: 73.0, lo: 32.7, mid: 43.9, hi: 54.6, parts: [32.81, 18.84, 8.64, 10.79, 1.92] },
    { every: 4, clock: 3, rec: 64.8, avg: 10.2, max: 20, mA: 55.7, lo: 23.7, mid: 32.8, hi: 44.4, parts: [27.86, 12.93, 4.92, 8.03, 1.92] },
    { every: 8, clock: 3, rec: 35.9, avg: 18.0, max: 36, mA: 44.4, lo: 19.0, mid: 25.5, hi: 37.4, parts: [25.54, 6.79, 3.18, 6.93, 1.92] },
    { every: 16, clock: 3, rec: 21.5, avg: 33.0, max: 68, mA: 36.6, lo: 16.4, mid: 21.5, hi: 29.1, parts: [24.38, 2.82, 2.30, 5.22, 1.92] },
  ],
  floor: { lo: 24.1, mid: 30.9, hi: 37.9 },
  strips: {      // one letter per packet: received, slept through, telemetry reply
    1: "RRRRRRRRRRRRRRRRRRRRRRRRTRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRRR",
    2: "R-R-R-R--R-R-R-R-R-R-R-RTRR-R-R-R-R-R-R--R-R-R-R-R-R-R-RR-R-R-R-",
    4: "R---R----R---R---R---RTR--R---R---R----R---R---R---R----R---R---",
    8: "R--------R-----R-RTR------R--------R-------R--------R-------R---",
    16: "R--------------R-RTR---------------R----------------R-----------",
  },
  steer: { 1: 0.0, 2: 0.7, 4: 2.1, 8: 4.7, 16: 10.4 },      // more aiming error, %
};
