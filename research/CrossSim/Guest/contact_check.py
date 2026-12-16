"""Contact instrumentation for a paired Gazebo flight."""
import csv
import time
import xml.etree.ElementTree as ET
from gz.msgs10.contacts_pb2 import Contacts


def instrument(filename):
    tree = ET.parse(filename)
    world = tree.find("world")
    ET.SubElement(world,"plugin",filename="gz-sim-contact-system",name="gz::sim::systems::Contact")
    link = world.find("model[@name='arenas']/link")
    names = [c.get("name") for c in link.findall("collision")]
    for name in names:
        assert link.find(f"collision[@name='{name}']") is not None
        sensor = ET.SubElement(link,"sensor",type="contact",name=name+"_sensor")
        contact = ET.SubElement(sensor,"contact")
        ET.SubElement(contact,"collision").text=name
        ET.SubElement(contact,"topic").text="/wia/contact/"+name
        ET.SubElement(sensor,"always_on").text="1"
        ET.SubElement(sensor,"update_rate").text="250"
    ET.indent(tree)
    tree.write(filename, encoding="utf-8", xml_declaration=True)
    return names


class Monitor:
    def __init__(self,node,names):
        self.rows = []
        self.node = node
        self.channels = {}
        for name in names:
            topic = "/wia/contact/"+name
            self.channels[topic] = lambda data,tag=name:self.receive(data,tag)
            node.subscribe(Contacts,topic,self.channels[topic])

    def receive(self,data,tag):
        stamp = data.header.stamp
        for hit in data.contact:
            self.rows.append((tag,round(stamp.sec+stamp.nsec*1e-9,6),
                hit.collision1.name,hit.collision2.name,len(hit.position)))

    def save(self,out):
        time.sleep(.3)
        for topic in self.channels:
            self.node.unsubscribe(topic)
        with (out/"contacts.csv").open("w",newline="") as f:
            w = csv.writer(f)
            w.writerow(["sensor","t","collision1","collision2","n_points"])
            w.writerows(sorted(self.rows,key=lambda r:r[1]))
        for method in ("APF","PPO"):
            if not any(r[0]==method+"_floor" and r[1]<1. for r in self.rows):
                raise RuntimeError("No positive floor control for "+method)
        print("Contact entries",len(self.rows),"post entries",sum("_post" in r[0] for r in self.rows))
