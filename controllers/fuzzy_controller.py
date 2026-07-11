import numpy as np
import skfuzzy as fuzz
from skfuzzy import control as ctrl

class FuzzyPID:

    def __init__(self):
        
        # Variables de entrada:
        # Error articular (rad)
        self.error = ctrl.Antecedent(np.linspace(-1.0, 1.0, 201), 'error')
        
        # Derivada del error articular (rad/s)
        self.dError = ctrl.Antecedent(np.linspace(-2.0, 2.0, 201), 'dError')

        # Variable de salida:

        self.deltaKp = ctrl.Consequent(np.linspace(-40.0, 40.0, 201), 'deltaKp')

        self.deltaKi = ctrl.Consequent(np.linspace(-8.0, 8.0, 201), 'deltaKi')

        self.deltaKd = ctrl.Consequent(np.linspace(-12.0, 12.0, 201), 'deltaKd')

        self.createMembershipFunctions()
        self.createRules()

        self.system = ctrl.ControlSystem(self.rules)

        self.simulation = ctrl.ControlSystemSimulation(self.system)

    
    def createMembershipFunctions(self):

        #Nombres
        # NB = Negative Big
        # NS = Negative Small
        # ZE = Zero
        # PS = Positive Small
        # PB = Positive Big
        names = ['NB', 'NS', 'ZE', 'PS', 'PB']

        # Entradas
        self.error.automf(names=names)
        self.dError.automf(names=names)

        # Salidas
        self.deltaKp.automf(names=names)
        self.deltaKi.automf(names=names)
        self.deltaKd.automf(names=names)
    
    def createRules(self):
        
        self.rules = [
            ctrl.Rule(
                self.error['PB'] & self.dError['ZE'],
                (
                    self.deltaKp['PB'],
                    self.deltaKi['NS'],
                    self.deltaKd['PS']
                )
            ),
            ctrl.Rule(
                self.error['NB'] & self.dError['ZE'],
                (
                    self.deltaKp['PB'],
                    self.deltaKi['NS'],
                    self.deltaKd['PS']
                )
            ),
            ctrl.Rule(
                self.error['ZE'] & self.dError['ZE'],
                (
                    self.deltaKp['ZE'],
                    self.deltaKi['PS'],
                    self.deltaKd['ZE']
                )
            ),
            ctrl.Rule(
                self.error['PS'] & self.dError['PB'],
                (
                    self.deltaKp['NS'],
                    self.deltaKi['ZE'],
                    self.deltaKd['PB']
                )
            ),
            ctrl.Rule(
                self.error['NS'] & self.dError['NB'],
                (
                    self.deltaKp['NS'],
                    self.deltaKi['ZE'],
                    self.deltaKd['PB']
                )
            )
        ]
    
    def inference(self, error, dError):
        self.simulation.input['error'] = error
        self.simulation.input['dError'] = dError

        self.simulation.compute()

        deltaKp = self.simulation.output['deltaKp']
        deltaKi = self.simulation.output['deltaKi']
        deltaKd = self.simulation.output['deltaKd']

        return deltaKp, deltaKi, deltaKd
    
    def updateGains(self, KpBase, KiBase, KdBase, error, dError):
        deltaKp, deltaKi, deltaKd = self.inference(error, dError)

        Kp = KpBase + deltaKp
        Ki = KiBase + deltaKi
        Kd = KdBase + deltaKd

        return Kp, Ki, Kd