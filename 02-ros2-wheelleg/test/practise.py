class add:
    def __init__(self,anum):
        self.value = anum
    def add(self,bnum):
        self.value+=bnum

c = add(2)
c.add(3)
print(c.value)

    
