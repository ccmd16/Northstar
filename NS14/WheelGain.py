"""根据实测等效惯量计算候选增益。只打印，不能直接导出控制配置。"""
import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import cont2discrete
import argparse

ap = argparse.ArgumentParser(description=__doc__)
for name in ('mass','height','radius','mxx','mxt','mtt','r'):
    ap.add_argument('--'+name,type=float,required=True)
ap.add_argument('--q',type=float,nargs=4,required=True)
d = ap.parse_args()
v = [d.mass,d.height,d.radius,d.mxx,d.mxt,d.mtt,d.r,*d.q]
M = np.array([[d.mxx,d.mxt],[d.mxt,d.mtt]])
if not np.all(np.isfinite(v)) or min(v)<=0 or np.linalg.eigvalsh(M).min()<=0:
    raise SystemExit('参数必须有限、正值，且等效惯量矩阵正定。')
A = np.zeros((4,4))
B = np.zeros((4,1))
A[0,1] = A[2,3] = 1
A[[1,3],2] = np.linalg.solve(M,[0,d.mass*9.81*d.height])
B[[1,3],0] = np.linalg.solve(M,[2/d.radius,-2])
a,b,*_ = cont2discrete((A,B,np.eye(4),np.zeros((4,1))),.003)
q,r = np.diag(d.q),np.array([[d.r]])
P = solve_discrete_are(a,b,q,r)
K = np.linalg.solve(r+b.T@P@b,b.T@P@a)
rho = max(abs(np.linalg.eigvals(a-b@K)))
if rho >= 1 or not np.isfinite(rho):
    raise SystemExit('线性模型未通过稳定性检查。')
print('每轮力矩为 -K 乘状态，候选 gain', K[0].tolist())
print('离散闭环极点模最大值',rho,'仅对输入的无延迟线性模型成立。')
