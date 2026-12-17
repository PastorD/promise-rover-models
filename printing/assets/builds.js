const buildPlans = {
  "display": {
    "name": "One piece",
    "counts": [
      1,
      0,
      1
    ],
    "blurb": "Fixed wheels, mast and drill. Uniform scaling changes no joint clearances.",
    "pdf": "PROMISE-One-piece.pdf",
    "rows": [
      {
        "file": "Display.3mf",
        "folder": "Common",
        "color": "White",
        "qty": 1,
        "parts": "13 display"
      }
    ],
    "steps": [
      {
        "title": "Set down all six wheels",
        "text": "Import Display.3mf. Keep the six flat tire patches on the plate. Use uniform scaling. The front drill points to the right in this view.",
        "check": "At 100%, the footprint is 241.1 \u00d7 208.8 mm. At 50%, it is 120.5 \u00d7 104.4 mm.",
        "new": [
          "13"
        ]
      },
      {
        "title": "Support the belly",
        "text": "Turn on supports from the build plate. Check the underside, the axle ends, nose and power pod in layer preview. Keep all six contact patches on the first layer.",
        "check": "This underside view is for support inspection. Print upright as in step 1.",
        "new": []
      },
      {
        "title": "Free the suspension openings",
        "text": "Let the part cool. Cut supports into short sections and pull away from the wheel faces. Hold the body when cleaning around the mast.",
        "check": "Stand the model on a flat surface. All six tires should touch. Every part is fixed.",
        "new": []
      }
    ],
    "labels": {
      "13": "Display"
    },
    "components": [
      {
        "index": 50
      }
    ]
  },
  "roll": {
    "name": "Rolling",
    "counts": [
      9,
      6,
      3
    ],
    "blurb": "Six rolling wheels on a fixed chassis. The mast and drill are fused.",
    "pdf": "PROMISE-Rolling.pdf",
    "rows": [
      {
        "file": "Rolling-white.3mf",
        "folder": "Common",
        "color": "White",
        "qty": 1,
        "parts": "14 body"
      },
      {
        "file": "Rolling-gray.3mf",
        "folder": "Common",
        "color": "Silver gray",
        "qty": 2,
        "parts": "15 runner \u00d72"
      },
      {
        "file": "05-Matte-black.3mf",
        "folder": "Gap",
        "color": "Matte black",
        "qty": 6,
        "parts": "05 wheel \u00d76"
      }
    ],
    "steps": [
      {
        "title": "Find the front",
        "text": "The two light arrays and drill tip mark the nose. Set the body upright. Viewed from behind, the mast is on the right.",
        "check": "Check the two integral mounting lugs on each side. Clear any brim or stringing.",
        "new": [
          "14"
        ]
      },
      {
        "title": "Fit the right runner",
        "text": "Point the high mounting hole toward the front. Match the two shaped openings to the molded lugs. Wheel posts face outward.",
        "check": "Check all three axle heights with the arrow gauge, then bond the two mounting flats.",
        "new": [
          "15R"
        ]
      },
      {
        "title": "Fit the left runner",
        "text": "Point the high mounting hole toward the front. Match the two shaped openings to the molded lugs. Wheel posts face outward.",
        "check": "Check all three axle heights with the arrow gauge, then bond the two mounting flats.",
        "new": [
          "15L"
        ]
      },
      {
        "title": "Mount the right wheels",
        "text": "Use three identical 05 wheels. Push the flat bed side onto each post with the deep rim facing out. Press on the central hex insert.",
        "check": "Bond just one hex flat per wheel. Spin each tire and keep adhesive out of the circular gap.",
        "new": [
          "05FR",
          "05MR",
          "05RR"
        ]
      },
      {
        "title": "Mount the left wheels",
        "text": "Use three identical 05 wheels. Push the flat bed side onto each post with the deep rim facing out. Press on the central hex insert.",
        "check": "Bond just one hex flat per wheel. Spin each tire and keep adhesive out of the circular gap.",
        "new": [
          "05FL",
          "05ML",
          "05RL"
        ]
      },
      {
        "title": "Check all six tires",
        "text": "Let the joints cure. Roll the model on a level table. Check for six contact patches and clear rims.",
        "check": "If one corner sits high, reseat the runner flat against both mounting pads. The mast and drill stay fixed.",
        "new": []
      }
    ],
    "labels": {
      "14": "Body",
      "15": "Runner",
      "05": "Wheel"
    },
    "components": [
      {
        "index": 4
      },
      {
        "index": 5
      },
      {
        "index": 8
      },
      {
        "index": 9
      },
      {
        "index": 41
      },
      {
        "index": 42
      },
      {
        "index": 43
      },
      {
        "index": 44
      },
      {
        "index": 46
      },
      {
        "index": 47
      },
      {
        "index": 48
      },
      {
        "index": 49
      },
      {
        "index": 51
      },
      {
        "index": 52
      },
      {
        "index": 53
      }
    ]
  },
  "straight": {
    "name": "Straight",
    "counts": [
      19,
      9,
      4
    ],
    "blurb": "Six wheels roll. Turn the mast, raise the drill and spin the auger.",
    "pdf": "PROMISE-Straight.pdf",
    "rows": [
      {
        "file": "White.3mf",
        "folder": "Common",
        "color": "White",
        "qty": 2,
        "parts": "01 chassis \u00b7 07 camera"
      },
      {
        "file": "Orange.3mf",
        "folder": "Common",
        "color": "Orange",
        "qty": 5,
        "parts": "04 frame key \u00d74 \u00b7 08 drill seat"
      },
      {
        "file": "Gray-straight.3mf",
        "folder": "Common",
        "color": "Silver gray",
        "qty": 3,
        "parts": "03 side frame \u00d72 \u00b7 02 power pod"
      },
      {
        "file": "05-Matte-black.3mf",
        "folder": "Gap",
        "color": "Matte black",
        "qty": 6,
        "parts": "05 wheel \u00d76"
      },
      {
        "file": "06-09-Gray.3mf",
        "folder": "Gap",
        "color": "Silver gray",
        "qty": 2,
        "parts": "06 mast \u00b7 09 drill rail"
      },
      {
        "file": "10-Auger.stl",
        "folder": "Gap",
        "color": "Orange",
        "qty": 1,
        "parts": "10 auger"
      }
    ],
    "steps": [
      {
        "title": "Identify the chassis",
        "text": "Set 01 on its flat belly. The two light arrays mark the front. The two rectangular sockets at the opposite end take the power pod.",
        "check": "Left and right are named from behind the rover looking toward the lights.",
        "new": [
          "01"
        ]
      },
      {
        "title": "Seat the rear power pod",
        "text": "Point both rectangular tabs forward. Line up the tabs with the rear sockets. Press the pod in with its ribbed end rising away from the box.",
        "check": "Dry-fit first. Apply gel adhesive only on the tabs. Both shoulders should seat evenly.",
        "new": [
          "02"
        ]
      },
      {
        "title": "Position the right frame",
        "text": "Match the higher through-hole to the front chassis pad. Keep the flat inside face against both pads and all three axles pointing out.",
        "check": "Check the three bare posts with the arrow gauge before mounting wheels. Remove the gauge.",
        "new": [
          "03R"
        ]
      },
      {
        "title": "Key the right frame",
        "text": "Pass both 04 keys through the frame from the outside and into the chassis. Keep the flat caps against the frame.",
        "check": "Use a tiny dot of adhesive on each fixed key. The recess has 0.30 mm of end clearance.",
        "new": [
          "04FR",
          "04BR"
        ]
      },
      {
        "title": "Position the left frame",
        "text": "Match the higher through-hole to the front chassis pad. Keep the flat inside face against both pads and all three axles pointing out.",
        "check": "Check the three bare posts with the arrow gauge before mounting wheels. Remove the gauge.",
        "new": [
          "03L"
        ]
      },
      {
        "title": "Key the left frame",
        "text": "Pass both 04 keys through the frame from the outside and into the chassis. Keep the flat caps against the frame.",
        "check": "Use a tiny dot of adhesive on each fixed key. The recess has 0.30 mm of end clearance.",
        "new": [
          "04FL",
          "04BL"
        ]
      },
      {
        "title": "Mount the right wheels",
        "text": "Use three identical 05 wheels. Push the flat bed side onto each post with the deep rim facing out. Press on the central hex insert.",
        "check": "Bond just one hex flat per wheel. Spin each tire and keep adhesive out of the circular gap.",
        "new": [
          "05FR",
          "05MR",
          "05RR"
        ]
      },
      {
        "title": "Mount the left wheels",
        "text": "Use three identical 05 wheels. Push the flat bed side onto each post with the deep rim facing out. Press on the central hex insert.",
        "check": "Bond just one hex flat per wheel. Spin each tire and keep adhesive out of the circular gap.",
        "new": [
          "05FL",
          "05ML",
          "05RL"
        ]
      },
      {
        "title": "Seat the mast",
        "text": "Fit the wide circular foot in the round pocket. Apply a dot of gel adhesive to the stationary outer edge only.",
        "check": "Rotate the stem through a full turn. No glue should reach the bottom of the spindle.",
        "new": [
          "06"
        ]
      },
      {
        "title": "Aim the camera",
        "text": "Seat 07 over the square peg. Turn the mast until the two lenses face the front lights.",
        "check": "Bond the square peg. The camera and stem rotate together.",
        "new": [
          "07"
        ]
      },
      {
        "title": "Fit the drill seat",
        "text": "Seat the rectangular foot of 08 into the narrow front slot beside the mast. The hex post points to the left, away from the mast.",
        "check": "Bond the flat shoe to the deck. Keep the hex post clear until the hinge is fitted.",
        "new": [
          "08"
        ]
      },
      {
        "title": "Mount the folding rail",
        "text": "Push the central hex insert onto the orange post. The long arm rests toward the rear. Keep the small tool end forward.",
        "check": "Turn the rail up and back. Bond only the hex insert to the post. Leave the round joint dry.",
        "new": [
          "09"
        ]
      },
      {
        "title": "Attach the auger",
        "text": "Center the base of 10 on the round relief in the front end. The cutting tip faces forward. Apply adhesive around the outer rim only.",
        "check": "Let the adhesive cure. Turn the bit by hand to confirm the shaft remains free.",
        "new": [
          "10"
        ]
      },
      {
        "title": "Check the moving joints",
        "text": "Roll all six wheels, turn the mast, raise the rail 90 degrees and spin the auger.",
        "check": "Lower the rail back onto its stops before moving the rover. The side frames stay rigid.",
        "new": []
      }
    ],
    "labels": {
      "01": "Chassis",
      "02": "Power pod",
      "06": "Mast",
      "07": "Camera",
      "08": "Drill seat",
      "09": "Drill rail",
      "10": "Auger",
      "03": "Side frame",
      "04": "Frame key",
      "05": "Wheel"
    },
    "components": [
      {
        "index": 0
      },
      {
        "index": 1
      },
      {
        "index": 2
      },
      {
        "index": 3
      },
      {
        "index": 4
      },
      {
        "index": 5
      },
      {
        "index": 6
      },
      {
        "index": 7
      },
      {
        "index": 8
      },
      {
        "index": 9
      },
      {
        "index": 10
      },
      {
        "index": 11
      },
      {
        "index": 12
      },
      {
        "index": 13
      },
      {
        "index": 14
      },
      {
        "index": 15
      },
      {
        "index": 16
      },
      {
        "index": 17
      },
      {
        "index": 40
      },
      {
        "index": 41
      },
      {
        "index": 42
      },
      {
        "index": 43
      },
      {
        "index": 44
      },
      {
        "index": 45
      },
      {
        "index": 46
      },
      {
        "index": 47
      },
      {
        "index": 48
      },
      {
        "index": 49
      }
    ]
  },
  "steer": {
    "name": "Steering",
    "counts": [
      27,
      13,
      4
    ],
    "blurb": "Four corners steer independently. The two middle wheels stay straight.",
    "pdf": "PROMISE-Steering.pdf",
    "rows": [
      {
        "file": "White.3mf",
        "folder": "Common",
        "color": "White",
        "qty": 2,
        "parts": "01 chassis \u00b7 07 camera"
      },
      {
        "file": "Orange.3mf",
        "folder": "Common",
        "color": "Orange",
        "qty": 5,
        "parts": "04 frame key \u00d74 \u00b7 08 drill seat"
      },
      {
        "file": "Gray-steering.3mf",
        "folder": "Common",
        "color": "Silver gray",
        "qty": 7,
        "parts": "03 side frame \u00d72 \u00b7 02 power pod \u00b7 12 carrier \u00d74"
      },
      {
        "file": "05-Matte-black.3mf",
        "folder": "Gap",
        "color": "Matte black",
        "qty": 6,
        "parts": "05 wheel \u00d76"
      },
      {
        "file": "06-09-Gray.3mf",
        "folder": "Gap",
        "color": "Silver gray",
        "qty": 2,
        "parts": "06 mast \u00b7 09 drill rail"
      },
      {
        "file": "10-Auger.stl",
        "folder": "Gap",
        "color": "Orange",
        "qty": 1,
        "parts": "10 auger"
      },
      {
        "file": "11-Gray.3mf",
        "folder": "Gap",
        "color": "Silver gray",
        "qty": 4,
        "parts": "11 swivel \u00d74"
      }
    ],
    "steps": [
      {
        "title": "Identify the chassis",
        "text": "Set 01 on its flat belly. The two light arrays mark the front. The two rectangular sockets at the opposite end take the power pod.",
        "check": "Left and right are named from behind the rover looking toward the lights.",
        "new": [
          "01"
        ]
      },
      {
        "title": "Seat the rear power pod",
        "text": "Point both rectangular tabs forward. Line up the tabs with the rear sockets. Press the pod in with its ribbed end rising away from the box.",
        "check": "Dry-fit first. Apply gel adhesive only on the tabs. Both shoulders should seat evenly.",
        "new": [
          "02"
        ]
      },
      {
        "title": "Load the right swivels",
        "text": "Insert both rectangular tongues from outside. Caps face up and diamond pegs point down. Seat each shoulder flush and hold its tongue against the socket roof.",
        "check": "Leave these joints dry until the three-post check. Both cases must be level.",
        "new": [
          "03R",
          "11FR",
          "11RR"
        ]
      },
      {
        "title": "Raise the right carriers",
        "text": "Push both 12 carriers up onto the diamond pegs from below. The long legs sit inboard. Aim the two hex posts outward, parallel to the center post.",
        "check": "The broad shoulder must touch the round land. The diamond reaches through the carrier.",
        "new": [
          "12FR",
          "12RR"
        ]
      },
      {
        "title": "Check the right axle line",
        "text": "Straighten all three axles. Slide the temporary gauge over the posts, arrow forward. All three shoulders must meet the same face. Remove the gauge.",
        "check": "Bond the tongues and diamond flats only. Keep the circular bearings dry.",
        "new": []
      },
      {
        "title": "Position the right frame",
        "text": "Match the higher through-hole to the front chassis pad. Keep the flat inside face against both pads and all three axles pointing out.",
        "check": "Check the three bare posts with the arrow gauge before mounting wheels. Remove the gauge.",
        "new": []
      },
      {
        "title": "Key the right frame",
        "text": "Pass both 04 keys through the frame from the outside and into the chassis. Keep the flat caps against the frame.",
        "check": "Use a tiny dot of adhesive on each fixed key. The recess has 0.30 mm of end clearance.",
        "new": [
          "04FR",
          "04BR"
        ]
      },
      {
        "title": "Load the left swivels",
        "text": "Insert both rectangular tongues from outside. Caps face up and diamond pegs point down. Seat each shoulder flush and hold its tongue against the socket roof.",
        "check": "Leave these joints dry until the three-post check. Both cases must be level.",
        "new": [
          "03L",
          "11FL",
          "11RL"
        ]
      },
      {
        "title": "Raise the left carriers",
        "text": "Push both 12 carriers up onto the diamond pegs from below. The long legs sit inboard. Aim the two hex posts outward, parallel to the center post.",
        "check": "The broad shoulder must touch the round land. The diamond reaches through the carrier.",
        "new": [
          "12FL",
          "12RL"
        ]
      },
      {
        "title": "Check the left axle line",
        "text": "Straighten all three axles. Slide the temporary gauge over the posts, arrow forward. All three shoulders must meet the same face. Remove the gauge.",
        "check": "Bond the tongues and diamond flats only. Keep the circular bearings dry.",
        "new": []
      },
      {
        "title": "Position the left frame",
        "text": "Match the higher through-hole to the front chassis pad. Keep the flat inside face against both pads and all three axles pointing out.",
        "check": "Check the three bare posts with the arrow gauge before mounting wheels. Remove the gauge.",
        "new": []
      },
      {
        "title": "Key the left frame",
        "text": "Pass both 04 keys through the frame from the outside and into the chassis. Keep the flat caps against the frame.",
        "check": "Use a tiny dot of adhesive on each fixed key. The recess has 0.30 mm of end clearance.",
        "new": [
          "04FL",
          "04BL"
        ]
      },
      {
        "title": "Mount the right wheels",
        "text": "Use three identical 05 wheels. Push the flat bed side onto each post with the deep rim facing out. Press on the central hex insert.",
        "check": "Bond just one hex flat per wheel. Spin each tire and keep adhesive out of the circular gap.",
        "new": [
          "05FR",
          "05MR",
          "05RR"
        ]
      },
      {
        "title": "Mount the left wheels",
        "text": "Use three identical 05 wheels. Push the flat bed side onto each post with the deep rim facing out. Press on the central hex insert.",
        "check": "Bond just one hex flat per wheel. Spin each tire and keep adhesive out of the circular gap.",
        "new": [
          "05FL",
          "05ML",
          "05RL"
        ]
      },
      {
        "title": "Seat the mast",
        "text": "Fit the wide circular foot in the round pocket. Apply a dot of gel adhesive to the stationary outer edge only.",
        "check": "Rotate the stem through a full turn. No glue should reach the bottom of the spindle.",
        "new": [
          "06"
        ]
      },
      {
        "title": "Aim the camera",
        "text": "Seat 07 over the square peg. Turn the mast until the two lenses face the front lights.",
        "check": "Bond the square peg. The camera and stem rotate together.",
        "new": [
          "07"
        ]
      },
      {
        "title": "Fit the drill seat",
        "text": "Seat the rectangular foot of 08 into the narrow front slot beside the mast. The hex post points to the left, away from the mast.",
        "check": "Bond the flat shoe to the deck. Keep the hex post clear until the hinge is fitted.",
        "new": [
          "08"
        ]
      },
      {
        "title": "Mount the folding rail",
        "text": "Push the central hex insert onto the orange post. The long arm rests toward the rear. Keep the small tool end forward.",
        "check": "Turn the rail up and back. Bond only the hex insert to the post. Leave the round joint dry.",
        "new": [
          "09"
        ]
      },
      {
        "title": "Attach the auger",
        "text": "Center the base of 10 on the round relief in the front end. The cutting tip faces forward. Apply adhesive around the outer rim only.",
        "check": "Let the adhesive cure. Turn the bit by hand to confirm the shaft remains free.",
        "new": [
          "10"
        ]
      },
      {
        "title": "Check the moving joints",
        "text": "Roll all six wheels, turn the mast, raise the rail 90 degrees and spin the auger. Turn all four corner carriers by hand.",
        "check": "Lower the rail back onto its stops before moving the rover. The side frames stay rigid.",
        "new": []
      }
    ],
    "labels": {
      "01": "Chassis",
      "02": "Power pod",
      "06": "Mast",
      "07": "Camera",
      "08": "Drill seat",
      "09": "Drill rail",
      "10": "Auger",
      "03": "Side frame",
      "04": "Frame key",
      "11": "Swivel",
      "12": "Carrier",
      "05": "Wheel"
    },
    "components": [
      {
        "index": 0
      },
      {
        "index": 1
      },
      {
        "index": 2
      },
      {
        "index": 3
      },
      {
        "index": 4
      },
      {
        "index": 5
      },
      {
        "index": 6
      },
      {
        "index": 7
      },
      {
        "index": 8
      },
      {
        "index": 9
      },
      {
        "index": 10
      },
      {
        "index": 11
      },
      {
        "index": 12
      },
      {
        "index": 13
      },
      {
        "index": 14
      },
      {
        "index": 15
      },
      {
        "index": 16
      },
      {
        "index": 17
      },
      {
        "index": 18
      },
      {
        "index": 19
      },
      {
        "index": 20
      },
      {
        "index": 21
      },
      {
        "index": 22
      },
      {
        "index": 23
      },
      {
        "index": 24
      },
      {
        "index": 25
      },
      {
        "index": 26
      },
      {
        "index": 27
      },
      {
        "index": 28
      },
      {
        "index": 29
      },
      {
        "index": 30
      },
      {
        "index": 31
      },
      {
        "index": 32
      },
      {
        "index": 33
      },
      {
        "index": 34
      },
      {
        "index": 35
      },
      {
        "index": 36
      },
      {
        "index": 37
      },
      {
        "index": 38
      },
      {
        "index": 39
      }
    ]
  },
  "terrain": {
    "name": "Rocker-bogie",
    "counts": [
      34,
      19,
      4
    ],
    "blurb": "Coupled rockers, two bogies, four steering corners and a sliding drill.",
    "pdf": "PROMISE-Rocker-bogie.pdf",
    "rows": [
      {
        "file": "Tub-white.3mf",
        "folder": "Common",
        "color": "White",
        "qty": 1,
        "parts": "16 tub"
      },
      {
        "file": "Deck-white.3mf",
        "folder": "Common",
        "color": "White",
        "qty": 2,
        "parts": "17 deck \u00b7 07 camera"
      },
      {
        "file": "Terrain-gray.3mf",
        "folder": "Common",
        "color": "Silver gray",
        "qty": 7,
        "parts": "22 bogie \u00d72 \u00b7 02 power pod \u00b7 12 carrier \u00d74"
      },
      {
        "file": "Terrain-orange.3mf",
        "folder": "Common",
        "color": "Orange",
        "qty": 5,
        "parts": "18 crank \u00d72 \u00b7 08 drill seat \u00b7 20 keeper \u00b7 26 lock pin"
      },
      {
        "file": "Linkage-orange.3mf",
        "folder": "Gap",
        "color": "Orange",
        "qty": 3,
        "parts": "19 equalizer \u00b7 23 bogie pin \u00d72"
      },
      {
        "file": "Feed-gray.3mf",
        "folder": "Gap",
        "color": "Silver gray",
        "qty": 4,
        "parts": "21 rocker \u00d72 \u00b7 24 guide \u00b7 25 slide"
      },
      {
        "file": "11-Gray.3mf",
        "folder": "Gap",
        "color": "Silver gray",
        "qty": 4,
        "parts": "11 swivel \u00d74"
      },
      {
        "file": "05-Matte-black.3mf",
        "folder": "Gap",
        "color": "Matte black",
        "qty": 6,
        "parts": "05 wheel \u00d76"
      },
      {
        "file": "06-Mast.stl",
        "folder": "Gap",
        "color": "Silver gray",
        "qty": 1,
        "parts": "06 mast"
      },
      {
        "file": "10-Auger.stl",
        "folder": "Gap",
        "color": "Orange",
        "qty": 1,
        "parts": "10 auger"
      }
    ],
    "steps": [
      {
        "title": "Pair the crank arms",
        "text": "Slide the rounded end of each 18 into an open fork on 19. The arms point forward. The journal on the middle of 19 points aft.",
        "check": "Keep both forks dry. The two square sockets face out along the same axis.",
        "new": [
          "19",
          "18L",
          "18R"
        ]
      },
      {
        "title": "Lower the linked arms",
        "text": "Place the tub with the two lights forward. Hold the three linked parts together. Lower them into 16 about 10 mm forward of their final location.",
        "check": "The central stub must clear the raised rear bearing block. Leave the lid off.",
        "new": [
          "16"
        ]
      },
      {
        "title": "Seat the center journal",
        "text": "Slide the group toward the rear until the round journal enters the bearing block. Align both square sockets with the side bores.",
        "check": "Look through the two round side holes. Both crank openings must be level.",
        "new": []
      },
      {
        "title": "Trap the balance beam",
        "text": "Press the narrow tongue of 20 into the floor socket just forward of the beam. Put a dot of gel adhesive on the tongue only.",
        "check": "Leave a visible gap between 19 and 20. The beam must rock freely on its rear journal.",
        "new": [
          "20"
        ]
      },
      {
        "title": "Overlap the right pivots",
        "text": "Put the shorter 22 behind the long 21. The bogie carries the middle axle. Bring the round half-thickness pads together, square socket inboard.",
        "check": "The rocker shaft points into the hull. The hex wheel axle points away from it.",
        "new": [
          "22R",
          "21R"
        ]
      },
      {
        "title": "Pin the right bogie",
        "text": "Push 23 through the round outer hole and into the square hole behind it. Bond only the last few millimeters of the square tip.",
        "check": "Press to the shoulder. Keep the round shaft and underside of the cap dry. The bogie must swing independently.",
        "new": [
          "23R"
        ]
      },
      {
        "title": "Load the right swivels",
        "text": "Insert both rectangular tongues from outside. Caps face up and diamond pegs point down. Seat each shoulder flush and hold its tongue against the socket roof.",
        "check": "Leave these joints dry until the three-post check. Both cases must be level.",
        "new": [
          "11FR",
          "11RR"
        ]
      },
      {
        "title": "Raise the right carriers",
        "text": "Push both 12 carriers up onto the diamond pegs from below. The long legs sit inboard. Aim the two hex posts outward, parallel to the center post.",
        "check": "The broad shoulder must touch the round land. The diamond reaches through the carrier.",
        "new": [
          "12FR",
          "12RR"
        ]
      },
      {
        "title": "Check the right axle line",
        "text": "Straighten all three axles. Slide the temporary gauge over the posts, arrow forward. All three shoulders must meet the same face. Remove the gauge.",
        "check": "Bond the tongues and diamond flats only. Keep the circular bearings dry. Hold both arms level during this check.",
        "new": []
      },
      {
        "title": "Engage the right rocker",
        "text": "Turn the rocker square level. Feed its integral shaft through the side bearing into crank 18. Support the crank through the open deck.",
        "check": "Apply a tiny dot only inside the crank square. Leave the round journal dry. Allow about 0.5 mm between the side pad and rocker.",
        "new": []
      },
      {
        "title": "Overlap the left pivots",
        "text": "Put the shorter 22 behind the long 21. The bogie carries the middle axle. Bring the round half-thickness pads together, square socket inboard.",
        "check": "The rocker shaft points into the hull. The hex wheel axle points away from it.",
        "new": [
          "22L",
          "21L"
        ]
      },
      {
        "title": "Pin the left bogie",
        "text": "Push 23 through the round outer hole and into the square hole behind it. Bond only the last few millimeters of the square tip.",
        "check": "Press to the shoulder. Keep the round shaft and underside of the cap dry. The bogie must swing independently.",
        "new": [
          "23L"
        ]
      },
      {
        "title": "Load the left swivels",
        "text": "Insert both rectangular tongues from outside. Caps face up and diamond pegs point down. Seat each shoulder flush and hold its tongue against the socket roof.",
        "check": "Leave these joints dry until the three-post check. Both cases must be level.",
        "new": [
          "11FL",
          "11RL"
        ]
      },
      {
        "title": "Raise the left carriers",
        "text": "Push both 12 carriers up onto the diamond pegs from below. The long legs sit inboard. Aim the two hex posts outward, parallel to the center post.",
        "check": "The broad shoulder must touch the round land. The diamond reaches through the carrier.",
        "new": [
          "12FL",
          "12RL"
        ]
      },
      {
        "title": "Check the left axle line",
        "text": "Straighten all three axles. Slide the temporary gauge over the posts, arrow forward. All three shoulders must meet the same face. Remove the gauge.",
        "check": "Bond the tongues and diamond flats only. Keep the circular bearings dry. Hold both arms level during this check.",
        "new": []
      },
      {
        "title": "Engage the left rocker",
        "text": "Turn the rocker square level. Feed its integral shaft through the side bearing into crank 18. Support the crank through the open deck.",
        "check": "Apply a tiny dot only inside the crank square. Leave the round journal dry. Allow about 0.5 mm between the side pad and rocker.",
        "new": []
      },
      {
        "title": "Test the open suspension",
        "text": "Hold the box still. Gently raise the right front socket. The left front socket should drop. Let the two bogies swing by hand.",
        "check": "If the arms bind, check the beam, keeper and crank shoulders before covering them. Keep the linkage free of glue.",
        "new": []
      },
      {
        "title": "Close the chassis",
        "text": "Match the deck to the light arrays. The round mast pocket sits at the front right. Rest the lid flat on the tub rim.",
        "check": "Use small removable adhesive dots on the outer rim if you want service access. Keep the entire mechanism clear.",
        "new": [
          "17"
        ]
      },
      {
        "title": "Seat the rear power pod",
        "text": "Point both rectangular tabs forward. Line up the tabs with the rear sockets. Press the pod in with its ribbed end rising away from the box.",
        "check": "Dry-fit first. Apply gel adhesive only on the tabs. Both shoulders should seat evenly.",
        "new": [
          "02"
        ]
      },
      {
        "title": "Mount the right wheels",
        "text": "Use three identical 05 wheels. Push the flat bed side onto each post with the deep rim facing out. Press on the central hex insert.",
        "check": "Bond just one hex flat per wheel. Spin each tire and keep adhesive out of the circular gap.",
        "new": [
          "05FR",
          "05MR",
          "05RR"
        ]
      },
      {
        "title": "Mount the left wheels",
        "text": "Use three identical 05 wheels. Push the flat bed side onto each post with the deep rim facing out. Press on the central hex insert.",
        "check": "Bond just one hex flat per wheel. Spin each tire and keep adhesive out of the circular gap.",
        "new": [
          "05FL",
          "05ML",
          "05RL"
        ]
      },
      {
        "title": "Seat the mast",
        "text": "Fit the wide circular foot in the round pocket. Apply a dot of gel adhesive to the stationary outer edge only.",
        "check": "Rotate the stem through a full turn. No glue should reach the bottom of the spindle.",
        "new": [
          "06"
        ]
      },
      {
        "title": "Aim the camera",
        "text": "Seat 07 over the square peg. Turn the mast until the two lenses face the front lights.",
        "check": "Bond the square peg. The camera and stem rotate together.",
        "new": [
          "07"
        ]
      },
      {
        "title": "Fit the drill seat",
        "text": "Seat the rectangular foot of 08 into the narrow front slot beside the mast. The hex post points to the left, away from the mast.",
        "check": "Bond the flat shoe to the deck. Keep the hex post clear until the hinge is fitted.",
        "new": [
          "08"
        ]
      },
      {
        "title": "Mount the folding rail",
        "text": "Push the central hex insert onto the orange post. The long arm rests toward the rear. Keep the small tool end forward.",
        "check": "Turn the rail up and back. Bond only the hex insert to the post. Leave the round joint dry.",
        "new": [
          "24"
        ]
      },
      {
        "title": "Thread the carriage",
        "text": "With the rail flat, line up the open channel of 25 with the front end of the dovetail. Slide toward the rear. The round auger recess faces forward.",
        "check": "Stop with the front faces nearly aligned and the forward round hole directly over the hole in 24. Keep both rails dry.",
        "new": [
          "25"
        ]
      },
      {
        "title": "Pin the stowed position",
        "text": "Insert 26 through the forward round hole of 25 and into 24. Its broad cap stays on the outside.",
        "check": "Leave this pin removable. The second hole selects full extension after the rail is upright.",
        "new": [
          "26"
        ]
      },
      {
        "title": "Attach the auger",
        "text": "Center the base of 10 on the round relief in the front end. The cutting tip faces forward. Apply adhesive around the outer rim only.",
        "check": "Let the adhesive cure. Turn the bit by hand to confirm the shaft remains free.",
        "new": [
          "10"
        ]
      },
      {
        "title": "Stand the drill upright",
        "text": "Set the rover on a flat table. Hold the carriage retracted and raise the rear of the rail through 90 degrees. Keep the pin in until the bit points down.",
        "check": "Turn the camera away if needed. Support the carriage by hand before removing the orange lock pin.",
        "new": []
      },
      {
        "title": "Feed to the surface",
        "text": "Remove 26. Slide the carriage down 70.1 mm. Line up its upper hole with the fixed hole and reinsert 26. The tip should just touch level ground.",
        "check": "Retract and pin before folding or rolling. Keep a hand on the carriage whenever the pin is out.",
        "new": []
      }
    ],
    "labels": {
      "16": "Tub",
      "17": "Deck",
      "19": "Equalizer",
      "20": "Keeper",
      "02": "Power pod",
      "06": "Mast",
      "07": "Camera",
      "08": "Drill seat",
      "24": "Guide",
      "25": "Slide",
      "26": "Lock pin",
      "10": "Auger",
      "18": "Crank",
      "21": "Rocker",
      "22": "Bogie",
      "23": "Bogie pin",
      "11": "Swivel",
      "12": "Carrier",
      "05": "Wheel"
    },
    "components": [
      {
        "index": 1
      },
      {
        "index": 4,
        "side": 1,
        "bogie": true
      },
      {
        "index": 5,
        "side": 1,
        "bogie": true
      },
      {
        "index": 8,
        "side": -1,
        "bogie": true
      },
      {
        "index": 9,
        "side": -1,
        "bogie": true
      },
      {
        "index": 10
      },
      {
        "index": 11
      },
      {
        "index": 12
      },
      {
        "index": 13
      },
      {
        "index": 20,
        "side": 1,
        "bogie": false
      },
      {
        "index": 21,
        "side": 1,
        "bogie": false
      },
      {
        "index": 22,
        "side": 1,
        "bogie": false
      },
      {
        "index": 23,
        "side": 1,
        "bogie": false
      },
      {
        "index": 24,
        "side": 1,
        "bogie": false
      },
      {
        "index": 25,
        "side": -1,
        "bogie": false
      },
      {
        "index": 26,
        "side": -1,
        "bogie": false
      },
      {
        "index": 27,
        "side": -1,
        "bogie": false
      },
      {
        "index": 28,
        "side": -1,
        "bogie": false
      },
      {
        "index": 29,
        "side": -1,
        "bogie": false
      },
      {
        "index": 30,
        "side": 1,
        "bogie": true
      },
      {
        "index": 31,
        "side": 1,
        "bogie": true
      },
      {
        "index": 32,
        "side": 1,
        "bogie": true
      },
      {
        "index": 33,
        "side": 1,
        "bogie": true
      },
      {
        "index": 34,
        "side": 1,
        "bogie": true
      },
      {
        "index": 35,
        "side": -1,
        "bogie": true
      },
      {
        "index": 36,
        "side": -1,
        "bogie": true
      },
      {
        "index": 37,
        "side": -1,
        "bogie": true
      },
      {
        "index": 38,
        "side": -1,
        "bogie": true
      },
      {
        "index": 39,
        "side": -1,
        "bogie": true
      },
      {
        "index": 54
      },
      {
        "index": 55
      },
      {
        "index": 56
      },
      {
        "index": 57
      },
      {
        "index": 58
      },
      {
        "index": 59
      },
      {
        "index": 60
      },
      {
        "index": 61
      },
      {
        "index": 62
      },
      {
        "index": 63
      },
      {
        "index": 64,
        "side": 1,
        "bogie": false
      },
      {
        "index": 65,
        "side": 1,
        "bogie": false
      },
      {
        "index": 66,
        "side": 1,
        "bogie": true
      },
      {
        "index": 67,
        "side": 1,
        "bogie": true
      },
      {
        "index": 68,
        "side": -1,
        "bogie": false
      },
      {
        "index": 69,
        "side": -1,
        "bogie": false
      },
      {
        "index": 70,
        "side": -1,
        "bogie": true
      },
      {
        "index": 71,
        "side": -1,
        "bogie": true
      }
    ]
  }
};
