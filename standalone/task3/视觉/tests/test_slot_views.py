import unittest
from config import defaults
from protocol import RecognitionSession
from slot_views import SlotViews
from test_task3 import det, unpack


LEFT = [det(3,100),det(1,240)]
RIGHT = [det(1,80),det(2,220)]


def settle(view,items,start=0):
    result=[]
    for stamp in range(start,start+351,50):result=view.observe(items,stamp)
    return result


class SlotViewTests(unittest.TestCase):
    def test_two_views_keep_old_numbers_and_identify_third(self):
        v=SlotViews()
        left=settle(v,LEFT)
        self.assertEqual([(d['shape'],d['slot']) for d in left],[(3,1),(1,2)])
        right=settle(v,RIGHT,400)
        self.assertEqual(v.mapping,{1:3,2:1,3:2})
        self.assertEqual([(d['shape'],d['slot']) for d in right],[(1,2),(2,3)])
        back=settle(v,LEFT,800)
        self.assertEqual([(d['shape'],d['slot']) for d in back],[(3,1),(1,2)])
        self.assertEqual(v.mapping,{1:3,2:1,3:2})

    def test_no_inferred_unseen_third_no_stale_center(self):
        s=RecognitionSession(defaults(),staged_slots=True)
        s.handle('ACK')
        for stamp in range(0,501,50):
            self.assertEqual(unpack(s.observe(LEFT,stamp))[2],0)
        self.assertNotIn(3,s.slots.mapping)
        for stamp in range(550,1051,50):packet=s.observe(RIGHT,stamp)
        self.assertEqual(unpack(packet)[1:3],(2,1))
        self.assertEqual(unpack(packet)[-1],3)
        self.assertEqual(unpack(packet)[4:6],(60,-20))
        self.assertEqual(unpack(s.observe([],1100))[2:],(0,0,0,0,0))
        self.assertEqual(s.slots.mapping,{1:3,2:1,3:2})

    def test_fast_pairs_and_bad_overlap_do_not_relabel(self):
        v=SlotViews();settle(v,LEFT)
        for i in range(15):
            jump = (i % 2) * 40
            shifted=[det(1,60+jump),det(2,200+jump)]
            self.assertEqual(v.observe(shifted,400+i*50),[])
        self.assertEqual(v.mapping,{1:3,2:1})
        for bad in ([det(2,80),det(3,220)],[det(1,80),det(3,220)],RIGHT[:1],
                    [det(1,80),det(1,220)]):
            self.assertEqual(settle(v,bad,1400),[])
            self.assertEqual(v.mapping,{1:3,2:1})

    def test_initial_pair_must_still_be_stationary(self):
        v=SlotViews()
        for i in range(15):
            self.assertEqual(v.observe([det(3,100-i*2),det(1,240-i*2)],i*50),[])
        self.assertEqual(v.mapping,{})

    def test_slow_continuous_right_search_confirms_third(self):
        s=RecognitionSession(defaults(),staged_slots=True);s.handle(4)
        for t in range(0,501,50):s.observe(LEFT,t)
        self.assertEqual(s.slots.mapping,{1:3,2:1})
        self.assertNotIn(3,s.slots.mapping)
        valid=0
        for i in range(20):
            # Both objects drift left as M1 slowly yaws right. No dwell stops.
            packet=s.observe([det(1,100-i*2),det(2,240-i*2)],550+i*50)
            data=unpack(packet)
            if i>=8:
                self.assertEqual(data[1:3],(2,1))
                self.assertEqual(data[-1],3)
                self.assertEqual(data[4],80-i*2) # actual moving center, no cached error
                valid+=1
        self.assertEqual(valid,12)
        self.assertEqual(s.slots.mapping,{1:3,2:1,3:2})

    def test_incoherent_pair_motion_does_not_confirm_third(self):
        v=SlotViews();settle(v,LEFT)
        for i in range(12):
            items=[det(1,60+(i%2)*8),det(2,220)]
            self.assertEqual(v.observe(items,400+i*50),[])
        self.assertNotIn(3,v.mapping)

    def test_repeated_start_preserves_mapping_during_scan(self):
        s=RecognitionSession(defaults(),staged_slots=True);s.handle(4)
        for t in range(0,501,50):s.observe(LEFT,t)
        for i in range(20):
            s.handle(4,0)
            packet=s.observe([det(1,100-i*2),det(2,240-i*2)],550+i*50)
        self.assertEqual(unpack(packet)[1:3],(2,1))
        self.assertEqual(unpack(packet)[-1],3)

    def test_wrong_full_scene_cannot_overwrite_known_slots(self):
        v=SlotViews();settle(v,LEFT)
        self.assertEqual(settle(v,[det(1,60),det(3,160),det(2,260)],400),[])
        self.assertEqual(v.mapping,{1:3,2:1})

    def test_stop_restart_discards_previous_scene(self):
        s=RecognitionSession(defaults(),staged_slots=True)
        s.handle(4)
        for t in range(0,501,50):s.observe(LEFT,t)
        s.handle(4,1)
        self.assertEqual(s.slots.mapping,{1:3,2:1})
        s.handle(0);s.handle('ACK')
        self.assertEqual(s.slots.mapping,{})

    def test_single_target_does_not_get_fake_global_slot(self):
        s=RecognitionSession(defaults(),staged_slots=True);s.handle(4)
        for t in range(0,1001,50):
            self.assertEqual(unpack(s.observe([det(2)],t))[2],0)
