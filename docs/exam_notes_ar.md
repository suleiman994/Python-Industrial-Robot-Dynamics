# ملخص عربي — Industrial Robot Dynamics

## المعادلة الأساسية

```text
M(q)q_ddot
+
C(q,q_dot)q_dot
+
g(q)
+
f(q_dot)
=
tau
```

## Forward Dynamics

```text
Known:
q, q_dot, tau

Find:
q_ddot
```

```text
q_ddot
=
M^(-1)
(
tau-Cq_dot-g-f
)
```

## Inverse Dynamics

```text
Known:
q, q_dot, q_ddot

Find:
tau
```

## Energy

```text
K
=
1/2
q_dot^T
M(q)
q_dot
```

```text
E
=
K+U
```

## Gravity Compensation

```text
tau
=
g(q)
```

## Computed Torque

```text
v
=
q_ddot_d
+
Kd(
q_dot_d-q_dot
)
+
Kp(
q_d-q
)
```

```text
tau
=
M(q)v
+
C(q,q_dot)q_dot
+
g(q)
+
f(q_dot)
```

## أهم نقطة

```text
Kinematically Reachable
does not always mean
Dynamically Feasible
```

الشرح الكامل و60 سؤال مع الإجابات موجودة داخل README.
