import numpy as np
import skfuzzy as fuzz
from skfuzzy import control as ctrl

class FuzzyPID:

    def __init__(self):
        
        # Variables de entrada:
        # Error articular (rad)
        print("1")
        self.error = ctrl.Antecedent(np.linspace(-1.0, 1.0, 201), 'error')
        
        print("2")
        # Derivada del error articular (rad/s)
        self.dError = ctrl.Antecedent(np.linspace(-2.0, 2.0, 201), 'dError')

        # Variable de salida:
        print("3")
        self.deltaKp = ctrl.Consequent(np.linspace(-40.0, 40.0, 201), 'deltaKp')

        self.deltaKi = ctrl.Consequent(np.linspace(-8.0, 8.0, 201), 'deltaKi')

        self.deltaKd = ctrl.Consequent(np.linspace(-12.0, 12.0, 201), 'deltaKd')

        print("4")
        self.createMembershipFunctions()

        print("5")
        self.createRules()

        print("6")
        self.system = ctrl.ControlSystem(self.rules)

        print("7")
        self.simulation = ctrl.ControlSystemSimulation(self.system)

        print("8")

    
    def createMembershipFunctions(self):

        # #Nombres
        # # NB = Negative Big
        # # NS = Negative Small
        # # ZE = Zero
        # # PS = Positive Small
        # # PB = Positive Big
        # names = ['NB', 'NS', 'ZE', 'PS', 'PB']

        # # Entradas
        # self.error.automf(5)
        # self.dError.automf(5)

        # # Salidas
        # self.deltaKp.automf(5)
        # self.deltaKi.automf(5)
        # self.deltaKd.automf(5)

        # Funciones de pertenencia para el Error
        self.error['NB'] = fuzz.trimf(self.error.universe, [-1.00, -1.00, -0.66])
        self.error['NM'] = fuzz.trimf(self.error.universe, [-1.00, -0.66, -0.33])
        self.error['NS'] = fuzz.trimf(self.error.universe, [-0.66, -0.33, 0.00])
        self.error['ZE'] = fuzz.trimf(self.error.universe, [-0.20, 0.00, 0.20])
        self.error['PS'] = fuzz.trimf(self.error.universe, [0.00, 0.33, 0.66])
        self.error['PM'] = fuzz.trimf(self.error.universe, [0.33, 0.66, 1.00])
        self.error['PB'] = fuzz.trimf(self.error.universe, [0.66, 1.00, 1.00])

        # Funciones de pertenencia para la Derivada del Error
        self.dError['NB'] = fuzz.trimf(self.dError.universe, [-2.00, -2.00, -1.33])
        self.dError['NM'] = fuzz.trimf(self.dError.universe, [-2.00, -1.33, -0.66])
        self.dError['NS'] = fuzz.trimf(self.dError.universe, [-1.33, -0.66, 0.00])
        self.dError['ZE'] = fuzz.trimf(self.dError.universe, [-0.40, 0.00, 0.40])
        self.dError['PS'] = fuzz.trimf(self.dError.universe, [0.00, 0.66, 1.33])
        self.dError['PM'] = fuzz.trimf(self.dError.universe, [0.66, 1.33, 2.00])
        self.dError['PB'] = fuzz.trimf(self.dError.universe, [1.33, 2.00, 2.00])

        # Funciones de pertenencia para deltaKp
        self.deltaKp['NB'] = fuzz.trimf(self.deltaKp.universe, [-40, -40, -26])
        self.deltaKp['NM'] = fuzz.trimf(self.deltaKp.universe, [-40, -26, -13])
        self.deltaKp['NS'] = fuzz.trimf(self.deltaKp.universe, [-26, -13, 0])
        self.deltaKp['ZE'] = fuzz.trimf(self.deltaKp.universe, [-5, 0, 5])
        self.deltaKp['PS'] = fuzz.trimf(self.deltaKp.universe, [0, 13, 26])
        self.deltaKp['PM'] = fuzz.trimf(self.deltaKp.universe, [13, 26, 40])
        self.deltaKp['PB'] = fuzz.trimf(self.deltaKp.universe, [26, 40, 40])

        # Funciones de pertenencia para deltaKi
        self.deltaKi['NB'] = fuzz.trimf(self.deltaKi.universe, [-8, -8, -5.3])
        self.deltaKi['NM'] = fuzz.trimf(self.deltaKi.universe, [-8, -5.3, -2.6])
        self.deltaKi['NS'] = fuzz.trimf(self.deltaKi.universe, [-5.3, -2.6, 0])
        self.deltaKi['ZE'] = fuzz.trimf(self.deltaKi.universe, [-1, 0, 1])
        self.deltaKi['PS'] = fuzz.trimf(self.deltaKi.universe, [0, 2.6, 5.3])
        self.deltaKi['PM'] = fuzz.trimf(self.deltaKi.universe, [2.6, 5.3, 8])
        self.deltaKi['PB'] = fuzz.trimf(self.deltaKi.universe, [5.3, 8, 8])

        # Funciones de pertenencia para deltaKd
        self.deltaKd['NB'] = fuzz.trimf(self.deltaKd.universe, [-12, -12, -8])
        self.deltaKd['NM'] = fuzz.trimf(self.deltaKd.universe, [-12, -8, -4])
        self.deltaKd['NS'] = fuzz.trimf(self.deltaKd.universe, [-8, -4, 0])
        self.deltaKd['ZE'] = fuzz.trimf(self.deltaKd.universe, [-2, 0, 2])
        self.deltaKd['PS'] = fuzz.trimf(self.deltaKd.universe, [0, 4, 8])
        self.deltaKd['PM'] = fuzz.trimf(self.deltaKd.universe, [4, 8, 12])
        self.deltaKd['PB'] = fuzz.trimf(self.deltaKd.universe, [8, 12, 12])

    def createRules(self):

        labels = ['NB', 'NM', 'NS', 'ZE', 'PS', 'PM', 'PB']
        #NB = Negative Big
        #NM = Negative Medium
        #NS = Negative Small
        #ZE = Zero
        #PS = Positive Small
        #PM = Positive Medium
        #PB = Positive Big

        kpTable = [
            # dError →   NB    NM    NS    ZE    PS    PM    PB
                    ['PB','PB','PB','PB','PM','PS','ZE'],   # Error NB
                    ['PB','PB','PM','PM','PS','ZE','NS'],   # Error NM
                    ['PM','PM','PM','PS','ZE','NS','NM'],   # Error NS
                    ['PS','PS','ZE','ZE','ZE','PS','PS'],   # Error ZE
                    ['NM','NS','ZE','PS','PM','PM','PM'],   # Error PS
                    ['NS','ZE','PS','PM','PM','PB','PB'],   # Error PM
                    ['ZE','PS','PM','PB','PB','PB','PB']    # Error PB
                    ]
        
        kiTable = [
                    ['NB','NB','NM','NM','NS','ZE','ZE'],
                    ['NB','NM','NM','NS','ZE','PS','PS'],
                    ['NM','NM','NS','ZE','PS','PM','PM'],
                    ['NS','NS','ZE','PB','ZE','PS','PS'],
                    ['PM','PM','PS','ZE','NS','NM','NM'],
                    ['PS','PS','ZE','NS','NM','NM','NB'],
                    ['ZE','ZE','NS','NM','NM','NB','NB']
                    ]
        
        kdTable = [
                # dError →   NB    NM    NS    ZE    PS    PM    PB
                    ['PB','PB','PM','PM','PS','ZE','ZE'],   # Error NB
                    ['PB','PM','PM','PS','ZE','NS','NS'],   # Error NM
                    ['PM','PM','PS','ZE','NS','NM','NM'],   # Error NS
                    ['PM','PS','ZE','ZE','ZE','PS','PM'],   # Error ZE
                    ['NM','NM','NS','ZE','PS','PM','PM'],   # Error PS
                    ['NS','NS','ZE','PS','PM','PM','PB'],   # Error PM
                    ['ZE','ZE','PS','PM','PM','PB','PB']    # Error PB
                ]
        


        self.rules = []

        for i, e in enumerate(labels):
            for j, de in enumerate(labels):
            
                self.rules.append(
                    ctrl.Rule(
                        self.error[e] & self.dError[de],
                        (
                            self.deltaKp[kpTable[i][j]],
                            self.deltaKi[kiTable[i][j]],
                            self.deltaKd[kdTable[i][j]]
                        )
                    )
                )

        # self.rules = [
        #     ctrl.Rule(
        #         self.error['PB'] & self.dError['ZE'],
        #         (
        #             self.deltaKp['PB'],
        #             self.deltaKi['NS'],
        #             self.deltaKd['PS']
        #         )
        #     ),
        #     ctrl.Rule(
        #         self.error['NB'] & self.dError['ZE'],
        #         (
        #             self.deltaKp['PB'],
        #             self.deltaKi['NS'],
        #             self.deltaKd['PS']
        #         )
        #     ),
        #     ctrl.Rule(
        #         self.error['ZE'] & self.dError['ZE'],
        #         (
        #             self.deltaKp['ZE'],
        #             self.deltaKi['PS'],
        #             self.deltaKd['ZE']
        #         )
        #     ),
        #     ctrl.Rule(
        #         self.error['PS'] & self.dError['PB'],
        #         (
        #             self.deltaKp['NS'],
        #             self.deltaKi['ZE'],
        #             self.deltaKd['PB']
        #         )
        #     ),
        #     ctrl.Rule(
        #         self.error['NS'] & self.dError['NB'],
        #         (
        #             self.deltaKp['NS'],
        #             self.deltaKi['ZE'],
        #             self.deltaKd['PB']
        #         )
        #     )
        # ]
    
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