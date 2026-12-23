[P, X0] = initAircraft();

[Xtrim, Utrim] = trimAircraft(15, P);

[A, B] = linearizeAircraft(Xtrim, Utrim, P);

syms s

I = eye(6);

M = s*I - A;

Be = B(:,2);

Mtheta = M;
Mtheta(:,5) = Be;

Gtheta = det(Mtheta)/det(M);

[num, den] = numden(Gtheta);


num = sym2poly(num);
den = sym2poly(den);

G = minreal(tf(num, den));

load('pitchController.mat', 'C');

Cz = c2d(C, 0.005, 'tustin');

[numd, dend] = tfdata(Cz, 'v');
