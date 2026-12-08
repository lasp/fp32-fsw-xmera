import numpy as np
import pytest

from xmera.architecture import messaging
from xmera.fp32 import attRefCorrectionF32
from xmera.utilities import RigidBodyKinematics as rbk
from xmera.utilities import SimulationBaseClass
from xmera.utilities import macros as mc


def truth_dcm_RN(sigma_RR0, transposed, sigma_R0N):
    dcm_RR0 = rbk.MRP2C(np.array(sigma_RR0))
    if transposed:
        dcm_RR0 = dcm_RR0.T
    return dcm_RR0 @ rbk.MRP2C(np.array(sigma_R0N))


@pytest.mark.parametrize("transposed", [False, True])
@pytest.mark.parametrize("reconfigure", [False, True])
def test_attRefCorrection(transposed, reconfigure):
    unit_task_name = "unitTask"
    unit_test_sim = SimulationBaseClass.SimBaseClass()
    test_proc = unit_test_sim.CreateNewProcess("TestProcess")
    test_proc.addTask(unit_test_sim.CreateNewTask(unit_task_name, mc.sec2nano(0.5)))

    module = attRefCorrectionF32.AttRefCorrection()
    module.modelTag = "attRefCorrection"
    unit_test_sim.AddModelToTask(unit_task_name, module)

    sigma_RR0 = np.array([-0.2, 0.1, 0.05])
    module.sigma_RR0 = sigma_RR0
    module.direction = (attRefCorrectionF32.CorrectionDirection_Transposed if transposed
                        else attRefCorrectionF32.CorrectionDirection_Direct)

    att_ref_in = messaging.AttRefMsgF32Payload()
    sigma_R0N = np.array([0.1, 0.2, 0.3])
    omega_R0N_N = np.array([0.01, -0.02, 0.03])
    domega_R0N_N = np.array([1e-4, 2e-4, -3e-4])
    att_ref_in.sigma_RN = sigma_R0N
    att_ref_in.omega_RN_N = omega_R0N_N
    att_ref_in.domega_RN_N = domega_R0N_N
    att_ref_msg = messaging.AttRefMsgF32().write(att_ref_in)
    module.attRefInMsg.subscribeTo(att_ref_msg)

    data_log = module.attRefOutMsg.recorder()
    unit_test_sim.AddModelToTask(unit_task_name, data_log)

    unit_test_sim.InitializeSimulation()
    unit_test_sim.ConfigureStopTime(mc.sec2nano(1.0))
    unit_test_sim.ExecuteSimulation()
    expected = [truth_dcm_RN(sigma_RR0, transposed, sigma_R0N)] * len(data_log.sigma_RN)

    if reconfigure:
        sigma_RR0_2 = np.array([0.3, -0.4, 0.2])
        module.sigma_RR0 = sigma_RR0_2
        module.reconfigure()
        unit_test_sim.ConfigureStopTime(mc.sec2nano(2.0))
        unit_test_sim.ExecuteSimulation()
        expected += [truth_dcm_RN(sigma_RR0_2, transposed, sigma_R0N)] * (len(data_log.sigma_RN) - len(expected))

    assert len(data_log.sigma_RN) == len(expected)
    for sigma_RN, dcm_RN in zip(data_log.sigma_RN, expected):
        np.testing.assert_allclose(rbk.MRP2C(np.array(sigma_RN)), dcm_RN, atol=1e-6, rtol=1e-6)
    for omega_RN_N, domega_RN_N in zip(data_log.omega_RN_N, data_log.domega_RN_N):
        np.testing.assert_allclose(omega_RN_N, omega_R0N_N, atol=1e-7, rtol=1e-6)
        np.testing.assert_allclose(domega_RN_N, domega_R0N_N, atol=1e-9, rtol=1e-6)
