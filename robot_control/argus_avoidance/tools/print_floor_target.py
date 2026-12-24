"""Generate the exact A4 target using ReportLab. No robot dependencies."""
from reportlab.pdfgen.canvas import Canvas
from reportlab.lib.pagesizes import A4, landscape
from reportlab.lib.units import mm
from reportlab.lib.colors import HexColor

def make(filename):
    c=Canvas(filename,pagesize=landscape(A4),invariant=True)
    c.setTitle("Argus | Floor reference 01")
    def label(x,y,s,size=10):
        c.setFont('Helvetica-Bold',size)
        c.drawCentredString(x*mm,y*mm,s)
    c.setFillColor(HexColor('#153248'))
    label(148.5,197,'ARGUS    /    FLOOR REFERENCE 01      •      FAR EDGE',11)
    c.setFillColorRGB(0,0,0)
    for i in range(8):
        for j in range(6):
            if (i+j)%2==0:
                c.rect((40.5+27*i)*mm,(24+27*j)*mm,27*mm,27*mm,stroke=0,fill=1)
    c.setLineWidth(.28*mm)
    for x in (98.5,198.5):
        c.line(x*mm,10*mm,x*mm,15*mm)
    c.line(98.5*mm,12*mm,198.5*mm,12*mm)
    label(148.5,14,'100 mm',8)
    label(55,11,'NEAR EDGE   /   ROBOT',10)
    label(241,11,'A4   /   PRINT AT 100%',10)
    c.showPage()
    c.save()

if __name__=='__main__':
    import sys
    make(sys.argv[1])
