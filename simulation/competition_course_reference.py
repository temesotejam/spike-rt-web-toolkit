"""Previously extracted ET Robocon course coordinate reference.
Coordinates from the archived hybrid_baseline.py, not a replacement raster.
Image coordinates: x right, y down; L mirrors R about x=528.5.
"""
import math
R_START=(570,35)
R_ROUTE=[(570,35),(570,620),(575,640),(590,655),(610,660),(960,660),(980,654),(994,640),(999,620),(999,550),(996,530),(985,505),(968,478),(945,451),(918,431),(889,416),(860,407),(829,404),(800,409),(775,423),(757,442),(747,460)]
R_ROUTE += [(686+59*math.cos(2*math.pi*i/64),460+59*math.sin(2*math.pi*i/64)) for i in range(1,65)]
R_ROUTE += [(744,480),(743,510),(752,548),(770,584),(797,615),(829,638),(864,653),(900,660),(960,660),(980,654),(994,640),(999,620),(999,250),(999,235)]
L_ROUTE=[(1057-x,y) for x,y in R_ROUTE]
# Archived hybrid model implies 4 mm/pixel (144 mm track / 36 px).
# This is provisional until checked against physical course dimensions.
MM_PER_PIXEL=4
