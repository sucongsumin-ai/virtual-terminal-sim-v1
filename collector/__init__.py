"""独立车载 Python 采集程序 collector/（方案 §3，核心资产）。

与 VTS 后端平级，不混进 backend/；VTS 只当“会说 NAVIS 的替身”，
真车到货后切换 IP 与驱动即可，核心逻辑零重写。
"""
