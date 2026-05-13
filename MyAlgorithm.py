import time


class MyAlgorithm(threading.Thread):

    def __init__(self, pick_place, client):
        """
        Initialize the algorithm with pick_place (manipulation API)
        and client (navigation API).
        """
        self.pick_place = pick_place
        self.client = client

        self.stopevent = threading.Event()
        self.pauseevent = threading.Event()

        threading.Thread.__init__(self, args=(self.stopevent, self.pauseevent))

    # --------------------------------------------------------------------------
    # NAVIGATION
    # --------------------------------------------------------------------------

    def move_to(self, target_name):
        """
        Navigate the mobile base to the pre-defined stop pose in front of
        the conveyor / target named `target_name`.

        Steps:
          1. Get the goal pose from the navigation yaml.
          2. Send it to the move_base action client.
          3. Spin-wait until move_base reports success.
        """
        self.pick_place.send_message("Moving to: " + target_name)

        # Retrieve the (x, y, theta) goal pose stored in navigation.yaml
        goal_pose = self.pick_place.get_target_pose(target_name)

        # Send goal to the move_base action client
        self.client.send_goal_to_client(goal_pose)

        # Wait until navigation is complete
        while True:
            result = self.client.get_result_from_client()
            if result:
                self.pick_place.send_message("Arrived at: " + target_name)
                break
            time.sleep(0.1)

    # --------------------------------------------------------------------------
    # MAIN ALGORITHM
    # --------------------------------------------------------------------------

    def myalgorithm(self, stopevent, pauseevent):
        """
        Full pick-and-place pipeline:
          • Pick each object from conveyor1 (the source conveyor).
          • Place it on its corresponding destination conveyor:
              - green_cylinder  → conveyor2  (green tray)
              - yellow_ball     → conveyor3  (yellow tray)
              - blue_box        → conveyor4  (blue tray)
        """

        # ── 0. Safety check helpers ──────────────────────────────────────────
        def check_stop():
            """Return True if the user pressed Stop."""
            return not stopevent.isSet()

        def wait_pause():
            """Block here if the user pressed Pause; resume on un-pause."""
            while not pauseevent.isSet():
                if check_stop():
                    return False
                time.sleep(0.1)
            return True

        # ── 1. Arm to travel-safe home ───────────────────────────────────────
        self.pick_place.send_message("=== Mobile Manipulation Start ===")
        self.pick_place.back_to_home()

        if check_stop():
            return
        if not wait_pause():
            return

        # ── 2. Mapping: object → destination conveyor ────────────────────────
        #   conveyor1 = source (objects sitting here)
        #   conveyor2 = green tray
        #   conveyor3 = yellow tray
        #   conveyor4 = blue tray
        object_destination = {
            "green_cylinder": "conveyor2",
            "yellow_ball":    "conveyor3",
            "blue_box":       "conveyor4",
        }

        # ── 3. Iterate over every object ─────────────────────────────────────
        for object_name, destination in object_destination.items():

            self.pick_place.send_message(
                "--- Handling: {} → {} ---".format(object_name, destination)
            )

            # ── 3a. Navigate to conveyor1 (source) ───────────────────────────
            self.move_to("conveyor1")

            if check_stop():
                return
            if not wait_pause():
                return

            # ── 3b. Prepare arm for pick ──────────────────────────────────────
            self.pick_place.move_to_pick_place_home()

            # ── 3c. Spawn the object model into the MoveIt planning scene ─────
            self.pick_place.spawn_all_objects()

            # ── 3d. Get object position in robot-arm frame ────────────────────
            object_pose = self.pick_place.get_object_pose(object_name)
            _, _, _, obj_x, obj_y, obj_z = self.pick_place.msg2pose(object_pose)

            self.pick_place.send_message(
                "Object '{}' at ({:.3f}, {:.3f}, {:.3f}) in arm frame".format(
                    object_name, obj_x, obj_y, obj_z
                )
            )

            # ── 3e. Determine gripper width from object shape ─────────────────
            #   get_object_info() returns (height, width, length, shape, color)
            obj_info = self.pick_place.get_object_info(object_name)
            shape = obj_info[3]

            if shape == "cylinder":
                gripper_width = 0.4     # moderate open
            elif shape == "sphere":
                gripper_width = 0.5     # wider – spheres are slippery
            else:                        # box
                gripper_width = 0.35

            # ── 3f. Pick ──────────────────────────────────────────────────────
            pick_position = self.pick_place.get_object_pose(object_name)
            self.pick_place.pickup(object_name, pick_position, gripper_width)

            self.pick_place.send_message("Picked up: " + object_name)

            # Remove planning-scene models before driving
            self.pick_place.clean_all_objects_in_scene()

            if check_stop():
                return
            if not wait_pause():
                return

            # ── 3g. Arm back to travel home (holding the object) ─────────────
            self.pick_place.back_to_home(move_gripper=False)

            # ── 3h. Navigate to destination conveyor ─────────────────────────
            self.move_to(destination)

            if check_stop():
                return
            if not wait_pause():
                return

            # ── 3i. Prepare arm for place ─────────────────────────────────────
            self.pick_place.move_to_pick_place_home(move_gripper=False)

            # ── 3j. Get target position in robot-arm frame ────────────────────
            target_position = self.pick_place.get_target_position(destination)

            # Spawn conveyor obstacle so MoveIt avoids it
            self.pick_place.spawn_obstacle_rviz(destination)

            # ── 3k. Place ─────────────────────────────────────────────────────
            self.pick_place.place(object_name, target_position)

            self.pick_place.send_message(
                "Placed '{}' on '{}'".format(object_name, destination)
            )

            # Clean conveyor model from scene
            self.pick_place.clean_scene(destination)

            if check_stop():
                return
            if not wait_pause():
                return

            # ── 3l. Arm back to travel home (gripper open) ────────────────────
            self.pick_place.back_to_home()

        # ── 4. All done ───────────────────────────────────────────────────────
        self.pick_place.send_message("=== All objects delivered. Task Complete! ===")
