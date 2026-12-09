#base class all the things on the field inherit from
class FieldEntity():
    def __init__(self, row, column, x, y):
        self.row = row
        self.column =column
        self.x=x
        self.y=y