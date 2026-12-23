def evidence(boxes):
 greens=[b for b in boxes if b[0]==0 and b[1]>=.30]
 if not greens:return (0,0,0,0,0,0)
 def center(b):return ((b[2]+b[4])//2,(b[3]+b[5])//2)
 def area(b):return (b[4]-b[2])*(b[5]-b[3])
 def crowded(b):
  x,y=center(b);w=b[4]-b[2];h=b[5]-b[3]
  for other in boxes:
   if other==b or other[1]<.27:continue
   u,v=center(other)
   if abs(x-u)<1.48*w and -.73*h<v-y<1.4*h:return True
  return False
 b=max(greens,key=lambda z:(center(z)[1]-abs(center(z)[0]-320)*2+min(120,area(z)//340)+(0 if crowded(z) else 45),z[1]))
 x,y=center(b)
 if len(boxes)>=4 and len(greens)>=2 and crowded(b) and area(b)<16000:
  return (0,x-320,y-240,area(b),128,0)
 return (1,x-320,y-240,area(b),65 if crowded(b) else 1,0)

