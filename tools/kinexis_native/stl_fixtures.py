"""Independent binary STL fixtures for import and fresh-slicing checks."""
import struct


def box(taper=1.0):
    vertices=[(-10,-4,0),(10,-4,0),(10,4,0),(-10,4,0),
              (-10*taper,-4,4.8),(10*taper,-4,4.8),(10*taper,4,4.8),(-10*taper,4,4.8)]
    faces=[(0,2,1),(0,3,2),(4,5,6),(4,6,7),(0,1,5),(0,5,4),
           (1,2,6),(1,6,5),(2,3,7),(2,7,6),(3,0,4),(3,4,7)]
    return vertices,faces


def binary_stl(vertices,faces):
    result=bytearray(b'Kinexis independent import fixture'.ljust(80,b'\0'))
    result+=struct.pack('<I',len(faces))
    for face in faces:
        result+=struct.pack('<12fH',0,0,0,*(n for i in face for n in vertices[i]),0)
    return bytes(result)
